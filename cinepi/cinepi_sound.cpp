#include "cinepi_sound.hpp"
#include "audio_denoise.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <regex>
#include <sstream>
#include <unordered_set>

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/select.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

constexpr int FIXED_AUDIO_SAMPLE_RATE = 48000;
constexpr int FALLBACK_AUDIO_SAMPLE_RATE = 44100;

constexpr int64_t PERIOD_FRAMES     = 480;            // 10 ms at 48 kHz
constexpr double  PREROLL_S         = 1.0;            // audio kept from before REC
constexpr int64_t POSTROLL_NS       = 500'000'000;    // audio kept after STOP
constexpr size_t  MAX_RECENT_POINTS = 1000;           // ~10 s of timestamps while idle

static int64_t monotonic_ns()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec;
}

static int run_with_stderr_capture(const std::string& cmd, std::string& first_line) {
    FILE* fp = popen((cmd + " 2>&1").c_str(), "r");
    if (!fp) {
        return -1;
    }

    std::string line_buf;
    char buf[1024];
    bool have_line = false;

    while (true) {
        size_t n = fread(buf, 1, sizeof(buf), fp);
        if (n == 0) {
            if (feof(fp) || ferror(fp)) {
                break;
            }
        } else if (!have_line) {
            line_buf.append(buf, n);
            auto pos = line_buf.find('\n');
            if (pos != std::string::npos) {
                first_line = line_buf.substr(0, pos);
                have_line = true;
            } else if (line_buf.size() > 1024) {
                first_line = line_buf;
                have_line = true;
            }
        }
    }

    if (have_line) {
        while (!first_line.empty() && (first_line.back() == '\r' || first_line.back() == '\n')) {
            first_line.pop_back();
        }
    } else {
        first_line.clear();
    }

    return pclose(fp);
}

static snd_pcm_format_t alsa_format(const std::string &fmt)
{
    if (fmt == "S16_LE")  return SND_PCM_FORMAT_S16_LE;
    if (fmt == "S24_3LE") return SND_PCM_FORMAT_S24_3LE;
    if (fmt == "S32_LE")  return SND_PCM_FORMAT_S32_LE;
    return SND_PCM_FORMAT_UNKNOWN;
}

static int bytes_for_format(const std::string &fmt)
{
    if (fmt == "S16_LE")  return 2;
    if (fmt == "S24_3LE") return 3;
    if (fmt == "S32_LE")  return 4;
    return 0;
}

CinePISound::CinePISound(CinePIRecorder *app) :
    app_(app),
    options_(app->GetOptions()),
    audioFormat(""),
    audioChannels(0),
    audioSampleRate(FIXED_AUDIO_SAMPLE_RATE),
    defaultDevice(""),
    canRecordAudio(false),
    abortThread_(false),
    udev(nullptr),
    udev_mon(nullptr),
    udev_fd(-1)
{
    console = spdlog::stdout_color_mt("cinepi_sound");
    console->set_level(spdlog::level::debug);
}

CinePISound::~CinePISound() {
    abortThread_ = true;
    queue_cv_.notify_all();
    if (capture_thread_.joinable())
        capture_thread_.join();
    writer_cv_.notify_all();
    if (writer_thread_.joinable())
        writer_thread_.join();
    if (sound_thread_.joinable())
        sound_thread_.join();
    if (udev_mon)
        udev_monitor_unref(udev_mon);
    if (udev)
        udev_unref(udev);
}

void CinePISound::start() {
    // The microphone is found and probed on the sound thread: the Codec
    // Zero takes ~1 s to deliver its first samples after power-on, and the
    // camera's start used to wait for it. The capture thread opens the
    // device once it is known, long before a take can start.
    sound_thread_   = std::thread(&CinePISound::soundThread, this);
    capture_thread_ = std::thread(&CinePISound::captureThread, this);
    writer_thread_  = std::thread(&CinePISound::writerThread, this);
}

/* ─────────────────────────────── device selection ─────────────────────────────── */

bool CinePISound::tryAudioConfig(const std::string& device, const std::string& format,
                                 int channels, int rate)
{
    std::ostringstream cmd;
    cmd << "arecord -D " << device
        << " -f " << format
        << " -c " << channels
        << " -r " << rate
        // A tenth of a second proves the format opens and delivers; the
        // whole second (-d 1) it used to record held up every camera start
        // by ~1 s per working candidate.
        << " -s " << std::max(1, rate / 10) << " -t raw -q";

    std::string stderr_one;
    int rc = run_with_stderr_capture(cmd.str(), stderr_one);
    int exit_code = -1;
    if (rc >= 0) {
        if (WIFEXITED(rc)) {
            exit_code = WEXITSTATUS(rc);
        } else if (WIFSIGNALED(rc)) {
            exit_code = 128 + WTERMSIG(rc);
        }
    }

    if (exit_code == 0) {
        console->info("Probe OK: {} (fmt {}, ch {}, {} Hz)", device, format, channels, rate);
        return true;
    } else {
        console->debug("Probe FAILED rc={} : {} | {}", exit_code, cmd.str(), stderr_one);
        return false;
    }
}

void CinePISound::detectRecordingDevices() {
    std::string list;
    {
        FILE* fp = popen("arecord -l 2>/dev/null", "r");
        if (fp) {
            char buf[512];
            while (fgets(buf, sizeof(buf), fp)) {
                list += buf;
            }
            pclose(fp);
        }
    }
    if (list.find("card ") == std::string::npos) {
        console->error("No recording devices detected!");
        canRecordAudio = false;
    } else {
        canRecordAudio = true;
    }
    console->debug("Audio device present: {}", canRecordAudio ? "yes" : "no");
}

std::vector<std::string> CinePISound::parseArecordAliases() {
    std::vector<std::string> aliases;
    std::unordered_set<std::string> seen;
    FILE* fp = popen("arecord -l 2>/dev/null", "r");
    if (!fp) {
        console->warn("parseArecordAliases(): failed to run arecord -l");
        return aliases;
    }

    std::regex re(R"(card\s+(\d+):.*device\s+(\d+):)");
    char buf[512];
    while (fgets(buf, sizeof(buf), fp)) {
        std::cmatch match;
        if (std::regex_search(buf, match, re)) {
            std::string card = match[1];
            std::string device = match[2];
            for (const auto& prefix : {"plughw:", "hw:"}) {
                std::string alias = std::string(prefix) + card + "," + device;
                if (seen.insert(alias).second) {
                    aliases.push_back(alias);
                }
            }
        }
    }
    pclose(fp);

    std::sort(aliases.begin(), aliases.end());
    aliases.erase(std::unique(aliases.begin(), aliases.end()), aliases.end());

    console->debug("parseArecordAliases(): discovered {} aliases", aliases.size());
    return aliases;
}

void CinePISound::parseHardwareParams() {
    // The capture thread holds the device open; let it go before probing.
    reopen_ = true;

    std::string fmt, dev;
    int channels = 0, sample_rate = 0;
    bool found = false;

    // Same order as cinemate's AudioMonitor: USB mics first, then the Codec
    // Zero HAT (the mic_codeczero dsnoop alias from docs/audio-recording.md).
    struct NamedConfig { const char* alias; const char* format; int channels; };
    const NamedConfig named[] = {
        {"mic_24bit",     "S24_3LE", 2},
        {"mic_16bit",     "S16_LE",  1},
        {"mic_codeczero", "S24_3LE", 2},
    };

    for (int rate : {FIXED_AUDIO_SAMPLE_RATE, FALLBACK_AUDIO_SAMPLE_RATE}) {
        for (const auto& cfg : named) {
            if (tryAudioConfig(cfg.alias, cfg.format, cfg.channels, rate)) {
                fmt = cfg.format; channels = cfg.channels; dev = cfg.alias; sample_rate = rate;
                found = true;
                break;
            }
        }
        if (!found) {
            for (const auto& alias : parseArecordAliases()) {
                for (int ch : {1, 2}) {
                    if (tryAudioConfig(alias, "S16_LE", ch, rate)) {
                        fmt = "S16_LE"; channels = ch; dev = alias; sample_rate = rate;
                        found = true;
                        break;
                    }
                }
                if (found) break;
            }
        }
        if (found) break;
        console->warn("parseHardwareParams(): no usable audio devices at {} Hz; trying next rate", rate);
    }

    {
        std::lock_guard<std::mutex> lk(cfg_mutex_);
        audioFormat     = found ? fmt : "";
        audioChannels   = found ? channels : 0;
        audioSampleRate = found ? sample_rate : 0;
        defaultDevice   = found ? dev : "";
    }
    canRecordAudio = found;
    reopen_ = true;

    if (found) {
        console->info("parseHardwareParams(): using {} ({} ch, {}) @ {} Hz", dev, channels, fmt, sample_rate);
        publishMicSelection();
    } else {
        console->error("parseHardwareParams(): no usable audio devices after probing aliases");
    }
}

void CinePISound::publishMicSelection() {
    std::ostringstream rc;
    {
        std::lock_guard<std::mutex> lk(cfg_mutex_);
        rc << "redis-cli MSET "
           << "MIC_PCM_ALIAS " << defaultDevice << ' '
           << "MIC_FORMAT " << audioFormat << ' '
           << "MIC_CHANNELS " << audioChannels << ' '
           << "MIC_RATE " << audioSampleRate << " >/dev/null";
    }
    int r = std::system(rc.str().c_str());
    int code = (r >= 0 && WIFEXITED(r)) ? WEXITSTATUS(r) : -1;
    console->debug("Published MIC_* to Redis (rc={})", code);
}

/* ─────────────────────────────── capture ─────────────────────────────── */

bool CinePISound::openPcm() {
    std::string dev, fmt;
    int channels, rate;
    {
        std::lock_guard<std::mutex> lk(cfg_mutex_);
        dev = defaultDevice; fmt = audioFormat; channels = audioChannels; rate = audioSampleRate;
    }
    if (!canRecordAudio || dev.empty())
        return false;

    snd_pcm_t *pcm = nullptr;
    int err = snd_pcm_open(&pcm, dev.c_str(), SND_PCM_STREAM_CAPTURE, 0);
    if (err < 0) {
        console->warn("Capture: can't open {}: {}", dev, snd_strerror(err));
        return false;
    }

    snd_pcm_hw_params_t *hw;
    snd_pcm_hw_params_alloca(&hw);
    snd_pcm_hw_params_any(pcm, hw);
    unsigned int urate = static_cast<unsigned int>(rate);
    snd_pcm_uframes_t period = PERIOD_FRAMES;
    snd_pcm_uframes_t buffer = static_cast<snd_pcm_uframes_t>(rate / 2);   // 0.5 s of slack
    if ((err = snd_pcm_hw_params_set_access(pcm, hw, SND_PCM_ACCESS_RW_INTERLEAVED)) < 0 ||
        (err = snd_pcm_hw_params_set_format(pcm, hw, alsa_format(fmt))) < 0 ||
        (err = snd_pcm_hw_params_set_channels(pcm, hw, channels)) < 0 ||
        (err = snd_pcm_hw_params_set_rate(pcm, hw, urate, 0)) < 0) {
        console->error("Capture: {} rejected {} {} ch {} Hz: {}", dev, fmt, channels, rate, snd_strerror(err));
        snd_pcm_close(pcm);
        return false;
    }
    snd_pcm_hw_params_set_period_size_near(pcm, hw, &period, nullptr);
    snd_pcm_hw_params_set_buffer_size_near(pcm, hw, &buffer);
    if ((err = snd_pcm_hw_params(pcm, hw)) < 0) {
        console->error("Capture: hw params failed on {}: {}", dev, snd_strerror(err));
        snd_pcm_close(pcm);
        return false;
    }

    {
        std::lock_guard<std::mutex> lk(state_mutex_);
        pcm_ = pcm;
        stream_format_ = fmt;
        stream_channels_ = channels;
        stream_rate_ = rate;
        const int frame_bytes = bytes_for_format(fmt) * channels;
        ring_.assign(static_cast<size_t>(PREROLL_S * rate) * frame_bytes, 0);
        ring_frames_ = 0;
        ring_pos_ = 0;
        recent_points_.clear();
        xrun_ = false;
        // A new stream can't be joined onto a take's timeline.
        if (take_)
            closeTake(monotonic_ns());
    }
    console->info("Capture: {} open ({} ch, {}, {} Hz, period {} / buffer {} frames)",
                  dev, channels, fmt, rate, period, buffer);
    return true;
}

void CinePISound::closePcm() {
    std::lock_guard<std::mutex> lk(state_mutex_);
    if (take_)
        closeTake(monotonic_ns());
    if (pcm_) {
        snd_pcm_close(pcm_);
        pcm_ = nullptr;
    }
}

void CinePISound::captureThread() {
    // Same priority as the DNG encode workers, so a busy encoder can't
    // starve the reader long enough to overrun the capture buffer.
    if (setpriority(PRIO_PROCESS, 0, -10) != 0)   // 0 = this thread on Linux
        console->warn("Capture: couldn't raise thread priority: {}", strerror(errno));

    while (!abortThread_) {
        reopen_ = false;
        if (!openPcm()) {
            for (int i = 0; i < 10 && !abortThread_ && !reopen_; ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        int frame_bytes;
        {
            std::lock_guard<std::mutex> lk(state_mutex_);
            frame_bytes = bytes_for_format(stream_format_) * stream_channels_;
        }
        std::vector<uint8_t> buf(PERIOD_FRAMES * frame_bytes);

        while (!abortThread_ && !reopen_) {
            snd_pcm_sframes_t n = snd_pcm_readi(pcm_, buf.data(), PERIOD_FRAMES);
            if (n == -EAGAIN)
                continue;
            if (n < 0) {
                if (n == -EPIPE || n == -ESTRPIPE) {
                    console->warn("Capture: overrun, recovering");
                    std::lock_guard<std::mutex> lk(state_mutex_);
                    xrun_ = true;
                }
                if (snd_pcm_recover(pcm_, static_cast<int>(n), 1) < 0) {
                    console->error("Capture: read failed: {}", snd_strerror(static_cast<int>(n)));
                    break;
                }
                continue;
            }

            // The newest captured frame (the one ALSA reports as `delay`
            // frames past what we've read) was sampled at about now. Any
            // scheduling delay only makes `now` late, never early, so the
            // conform fits the lower edge of these points.
            const int64_t now = monotonic_ns();
            snd_pcm_sframes_t delay = 0;
            if (snd_pcm_delay(pcm_, &delay) < 0)
                delay = 0;
            onAudio(buf.data(), n, now, delay);
        }
        closePcm();
    }
}

void CinePISound::onAudio(const uint8_t *data, int64_t frames, int64_t now_ns, int64_t delay)
{
    std::lock_guard<std::mutex> lk(state_mutex_);
    const int rate = stream_rate_;
    const int frame_bytes = bytes_for_format(stream_format_) * stream_channels_;
    if (frame_bytes <= 0 || rate <= 0)
        return;

    auto append = [&](const uint8_t *src, int64_t n) {
        // Ring buffer for pre-roll
        const int64_t ring_cap = static_cast<int64_t>(ring_.size() / frame_bytes);
        for (int64_t done = 0; done < n && ring_cap > 0; ) {
            int64_t chunk = std::min(n - done, ring_cap - ring_pos_);
            if (src)
                std::memcpy(&ring_[ring_pos_ * frame_bytes], src + done * frame_bytes, chunk * frame_bytes);
            else
                std::memset(&ring_[ring_pos_ * frame_bytes], 0, chunk * frame_bytes);
            ring_pos_ = (ring_pos_ + chunk) % ring_cap;
            done += chunk;
        }
        ring_frames_ = std::min(ring_cap, ring_frames_ + n);

        // Never touch the disk here: a write can block for a second or more
        // while the DNG writers are flushing, which overruns the capture.
        // The writer thread spools take_->pending to the capture file.
        if (take_) {
            if (src)
                take_->pending.insert(take_->pending.end(), src, src + n * frame_bytes);
            else
                take_->pending.resize(take_->pending.size() + n * frame_bytes, 0);
        }
        total_samples_ += n;
    };

    // After an overrun ALSA drops the frames it couldn't deliver. Put the
    // same length of silence in their place so sample index still maps
    // straight onto time.
    if (xrun_ && !recent_points_.empty()) {
        const TimePoint &last = recent_points_.back();
        const int64_t expected = last.sample + (now_ns - last.t_ns) * rate / 1'000'000'000LL;
        const int64_t have = total_samples_ + frames + delay;
        const int64_t gap = expected - have;
        if (gap > 0 && gap < 10LL * rate) {
            console->warn("Capture: filled {} lost frames with silence", gap);
            append(nullptr, gap);
        }
    }
    xrun_ = false;

    // Start of a take: spool the pre-roll, then everything after it.
    if (start_requested_) {
        start_requested_ = false;
        if (take_)
            closeTake(now_ns);    // previous take still in its post-roll

        auto take = std::make_unique<Take>();
        take->folder = pending_folder_;
        std::string dir = options_->mediaDest + "/" + take->folder;
        take->wav_path = dir + "/" + take->folder + ".wav";
        take->capture_path = dir + "/" + take->folder + ".wav.capture";
        take->format = stream_format_;
        take->channels = stream_channels_;
        take->rate = rate;
        const int64_t ring_cap = static_cast<int64_t>(ring_.size() / frame_bytes);
        const int64_t start = (ring_pos_ - ring_frames_ + ring_cap) % ring_cap;
        take->pending.reserve(static_cast<size_t>(rate) * frame_bytes * 2);
        for (int64_t done = 0; done < ring_frames_; ) {
            int64_t pos = (start + done) % ring_cap;
            int64_t chunk = std::min(ring_frames_ - done, ring_cap - pos);
            const uint8_t *p = &ring_[pos * frame_bytes];
            take->pending.insert(take->pending.end(), p, p + chunk * frame_bytes);
            done += chunk;
        }
        take->file_start_sample = total_samples_ - ring_frames_;
        take->points.assign(recent_points_.begin(), recent_points_.end());
        take_ = std::move(take);
        writer_cv_.notify_one();
    }

    append(data, frames);

    const TimePoint tp{ total_samples_ + delay, now_ns };
    recent_points_.push_back(tp);
    while (recent_points_.size() > MAX_RECENT_POINTS)
        recent_points_.pop_front();
    if (take_)
        take_->points.push_back(tp);

    if (take_ && take_->stop_deadline_ns && now_ns >= take_->stop_deadline_ns)
        closeTake(now_ns);
}

// state_mutex_ must be held
void CinePISound::closeTake(int64_t now_ns)
{
    if (!take_)
        return;
    if (!take_->stop_deadline_ns) {
        // The stream went away mid-take; finalise what we have.
        console->warn("Capture: take {} cut short by a device change", take_->folder);
        take_->stop_deadline_ns = now_ns;
    }
    // The writer thread flushes what's left, closes the file and queues
    // the take for finalise().
    closing_.push_back(std::move(take_));
    writer_cv_.notify_one();
}

void CinePISound::writerThread()
{
    struct Work { Take *take; std::vector<uint8_t> data; bool last; };
    std::vector<std::unique_ptr<Take>> finished;

    while (true) {
        std::vector<Work> work;
        bool stop;
        {
            std::unique_lock<std::mutex> lk(state_mutex_);
            writer_cv_.wait_for(lk, std::chrono::milliseconds(100));
            stop = abortThread_;
            // Swap buffers out under the lock; the writes happen outside it.
            if (take_ && !take_->pending.empty()) {
                work.push_back({ take_.get(), {}, false });
                work.back().data.swap(take_->pending);
            }
            for (auto &t : closing_) {
                work.push_back({ t.get(), {}, true });
                work.back().data.swap(t->pending);
                finished.push_back(std::move(t));
            }
            closing_.clear();
        }

        for (auto &w : work) {
            Take &t = *w.take;
            if (!t.capture && !t.capture_failed) {
                t.capture = fopen(t.capture_path.c_str(), "wb");
                if (!t.capture) {
                    t.capture_failed = true;
                    console->error("Capture: can't create {}: {}", t.capture_path, strerror(errno));
                }
            }
            if (t.capture && !w.data.empty() &&
                fwrite(w.data.data(), 1, w.data.size(), t.capture) != w.data.size()) {
                console->error("Capture: writing {} failed: {}", t.capture_path, strerror(errno));
                t.capture_failed = true;
            }
            if (w.last && t.capture) {
                fclose(t.capture);
                t.capture = nullptr;
            }
        }

        if (!finished.empty()) {
            std::lock_guard<std::mutex> qlk(queue_mutex_);
            for (auto &t : finished)
                finalise_queue_.push_back(std::move(t));
            finished.clear();
            queue_cv_.notify_one();
        }

        if (stop)
            break;
    }
}

void CinePISound::record_start() {
    if (!canRecordAudio) {
        console->warn("record_start(): no microphone, recording picture only");
        return;
    }
    std::lock_guard<std::mutex> lk(state_mutex_);
    if (!pcm_) {
        console->warn("record_start(): capture isn't running, recording picture only");
        return;
    }
    std::filesystem::create_directories(options_->mediaDest + "/" + options_->folder);
    pending_folder_ = options_->folder;
    start_requested_ = true;
    console->info("record_start(): audio for {}", pending_folder_);
}

void CinePISound::record_stop(const std::vector<int64_t> &frame_ts_ns,
                              std::pair<int32_t, int32_t> nominal_fps,
                              int64_t tc_start_frames, int tc_base,
                              const std::array<uint16_t, 3> &date,
                              double sync_offset_ms,
                              double noise_reduction_db)
{
    std::lock_guard<std::mutex> lk(state_mutex_);
    start_requested_ = false;
    if (!take_ || take_->stop_deadline_ns) {
        console->info("record_stop(): no audio take in progress");
        return;
    }
    const int64_t now = monotonic_ns();
    take_->frame_ts_ns = frame_ts_ns;
    take_->fps = nominal_fps;
    take_->tc_start_frames = tc_start_frames;
    take_->tc_base = tc_base;
    take_->date = date;
    take_->sync_offset_ms = sync_offset_ms;
    take_->noise_reduction_db = noise_reduction_db;
    take_->stop_deadline_ns = now + POSTROLL_NS;

    // SensorTimestamp should be CLOCK_MONOTONIC; the last frame is only a
    // frame or two old if so. Logged so a clock mismatch is easy to spot.
    if (!frame_ts_ns.empty())
        console->info("record_stop(): {} frames, last frame is {:.1f} ms old on CLOCK_MONOTONIC",
                      frame_ts_ns.size(), (now - frame_ts_ns.back()) / 1e6);
}

bool CinePISound::drain(std::chrono::milliseconds timeout)
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    bool logged = false;
    while (true) {
        bool busy;
        {
            std::lock_guard<std::mutex> lk(state_mutex_);
            // take_ is only still open here if record_stop() was never
            // called for it, which can't finish on its own; don't wait on it.
            busy = (take_ && take_->stop_deadline_ns) || !closing_.empty();
        }
        {
            std::lock_guard<std::mutex> lk(queue_mutex_);
            busy = busy || !finalise_queue_.empty() || finalising_;
        }
        if (!busy)
            return true;
        if (!logged) {
            console->info("drain(): waiting for the last take's audio to be written");
            logged = true;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            console->warn("drain(): gave up after {} ms with audio still pending", timeout.count());
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

/* ─────────────────────────────── conform ─────────────────────────────── */

namespace {

constexpr int kHalf   = 16;
constexpr int kTaps   = 2 * kHalf;
constexpr int kPhases = 1024;

// Kaiser-windowed sinc, one row of kTaps weights per fractional phase.
// Tap j weighs input sample floor(x) + j - (kHalf - 1).
const std::vector<float> &sinc_table()
{
    static const std::vector<float> table = [] {
        const double fc = 0.95, beta = 8.0;
        auto i0 = [](double x) {
            double sum = 1.0, term = 1.0;
            for (int k = 1; k < 60; ++k) {
                term *= (x / (2.0 * k)) * (x / (2.0 * k));
                sum += term;
                if (term < 1e-14 * sum) break;
            }
            return sum;
        };
        const double i0b = i0(beta);
        std::vector<float> t((kPhases + 1) * kTaps);
        for (int p = 0; p <= kPhases; ++p) {
            const double f = static_cast<double>(p) / kPhases;
            double sum = 0.0;
            std::array<double, kTaps> row{};
            for (int j = 0; j < kTaps; ++j) {
                const double d = (j - (kHalf - 1)) - f;
                const double r = d / kHalf;
                const double w = std::abs(r) >= 1.0 ? 0.0 : i0(beta * std::sqrt(1.0 - r * r)) / i0b;
                const double s = d == 0.0 ? fc : std::sin(M_PI * fc * d) / (M_PI * d);
                row[j] = s * w;
                sum += row[j];
            }
            for (int j = 0; j < kTaps; ++j)
                t[p * kTaps + j] = static_cast<float>(row[j] / sum);
        }
        return t;
    }();
    return table;
}

void put_le(std::vector<uint8_t> &v, uint64_t value, int bytes)
{
    for (int i = 0; i < bytes; ++i)
        v.push_back(static_cast<uint8_t>(value >> (8 * i)));
}

void put_str(std::vector<uint8_t> &v, const std::string &s, size_t width)
{
    for (size_t i = 0; i < width; ++i)
        v.push_back(i < s.size() ? static_cast<uint8_t>(s[i]) : 0);
}

struct LineFit { double a; double b; };   // y = a + b * x

LineFit fit_line(const std::vector<double> &x, const std::vector<double> &y)
{
    const size_t n = x.size();
    double mx = 0, my = 0;
    for (size_t i = 0; i < n; ++i) { mx += x[i]; my += y[i]; }
    mx /= n; my /= n;
    double sxx = 0, sxy = 0;
    for (size_t i = 0; i < n; ++i) {
        sxx += (x[i] - mx) * (x[i] - mx);
        sxy += (x[i] - mx) * (y[i] - my);
    }
    const double b = sxx > 0 ? sxy / sxx : 0.0;
    return { my - b * mx, b };
}

} // namespace

void CinePISound::finalise(Take &take)
{
    const auto &fts = take.frame_ts_ns;
    const int in_bytes = bytes_for_format(take.format);
    const int ch = take.channels;
    const int frame_bytes = in_bytes * ch;

    if (fts.empty() || take.points.size() < 10 || frame_bytes <= 0) {
        console->error("finalise({}): not enough data ({} frames, {} timestamps); keeping {}",
                       take.folder, fts.size(), take.points.size(), take.capture_path);
        return;
    }

    int fd = open(take.capture_path.c_str(), O_RDONLY);
    if (fd < 0) {
        console->error("finalise({}): can't open {}", take.folder, take.capture_path);
        return;
    }
    const int64_t in_frames = static_cast<int64_t>(lseek(fd, 0, SEEK_END)) / frame_bytes;

    // ── 1. Audio clock: time of stream sample s is t0 + (s - s0) * ns_per_sample.
    //       Slope by least squares; offset from the lower edge, since every
    //       timestamp is the true capture time plus some scheduling delay.
    const int64_t s0 = take.points.front().sample;
    const int64_t t_ref = take.points.front().t_ns;
    std::vector<double> xs, ys;
    xs.reserve(take.points.size()); ys.reserve(take.points.size());
    for (const auto &p : take.points) {
        xs.push_back(static_cast<double>(p.sample - s0));
        ys.push_back(static_cast<double>(p.t_ns - t_ref));
    }
    double ns_per_sample = fit_line(xs, ys).b;
    const double nominal_ns = 1e9 / take.rate;
    if (!(std::abs(ns_per_sample / nominal_ns - 1.0) < 0.005)) {
        console->warn("finalise({}): audio clock fit {:.3f} ns/sample is implausible; using nominal",
                      take.folder, ns_per_sample);
        ns_per_sample = nominal_ns;
    }
    double t0 = 1e300, jitter = 0;
    for (size_t i = 0; i < xs.size(); ++i)
        t0 = std::min(t0, ys[i] - ns_per_sample * xs[i]);
    for (size_t i = 0; i < xs.size(); ++i)
        jitter = std::max(jitter, ys[i] - ns_per_sample * xs[i] - t0);

    // ── 2. Frames: split at dropped frames, fit a line to each run so frame
    //       jitter doesn't turn into audio jitter.
    const size_t nfr = fts.size();
    double t_frame = 1e9 * take.fps.second / take.fps.first;
    if (nfr > 1) {
        std::vector<double> d;
        for (size_t i = 1; i < nfr; ++i)
            d.push_back(static_cast<double>(fts[i] - fts[i - 1]));
        std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
        t_frame = d[d.size() / 2];
    }
    std::vector<size_t> seg_start{0};
    for (size_t i = 1; i < nfr; ++i)
        if (fts[i] - fts[i - 1] > 1.5 * t_frame)
            seg_start.push_back(i);
    std::vector<LineFit> seg_fit;
    std::vector<size_t> seg_of(nfr);
    for (size_t s = 0; s < seg_start.size(); ++s) {
        const size_t a = seg_start[s];
        const size_t b = s + 1 < seg_start.size() ? seg_start[s + 1] : nfr;
        std::vector<double> kx, ky;
        for (size_t k = a; k < b; ++k) {
            kx.push_back(static_cast<double>(k));
            ky.push_back(static_cast<double>(fts[k] - t_ref));
            seg_of[k] = s;
        }
        LineFit f = kx.size() > 1 ? fit_line(kx, ky) : LineFit{ ky[0] - t_frame * kx[0], t_frame };
        seg_fit.push_back(f);
    }

    // ── 3. Output: frames * (1 / nominal fps) of audio, sample 0 on frame 0.
    const int out_rate = take.rate;
    const double num = take.fps.first, den = take.fps.second;
    const int64_t out_frames = std::llround(nfr * out_rate * den / num);
    const double offset_ns = take.sync_offset_ms * 1e6;

    auto src_pos = [&](int64_t n) {
        const double p = n * num / (den * out_rate);                  // frame position
        const size_t k = std::min(static_cast<size_t>(p), nfr - 1);
        const LineFit &f = seg_fit[seg_of[k]];
        const double t = f.a + f.b * p - offset_ns;                   // capture time
        return (t - t0) / ns_per_sample + static_cast<double>(s0 - take.file_start_sample);
    };

    const double first_src = src_pos(0);
    const double ratio = (src_pos(out_frames - 1) - first_src) / std::max<int64_t>(1, out_frames - 1);
    if (first_src < 0)
        console->warn("finalise({}): audio starts {:.1f} ms after the first frame; padding with silence",
                      take.folder, -first_src * 1e3 / take.rate);

    // ── 4. Write the WAV: fmt, bext, iXML, data.
    const int out_bits = take.format == "S16_LE" ? 16 : 24;
    const int out_bytes = out_bits / 8;
    const uint64_t data_size = static_cast<uint64_t>(out_frames) * ch * out_bytes;

    const int64_t tc_frames = std::max<int64_t>(0, take.tc_start_frames);
    const uint64_t time_ref = static_cast<uint64_t>(std::llround(tc_frames * out_rate * den / num));
    const int tb = std::max(1, take.tc_base);
    char tc_time[48], tc_full[64], date_str[48];
    snprintf(tc_time, sizeof(tc_time), "%02d:%02d:%02d",
             int(tc_frames / (tb * 3600LL)), int((tc_frames / (tb * 60LL)) % 60), int((tc_frames / tb) % 60));
    snprintf(tc_full, sizeof(tc_full), "%s:%02d", tc_time, int(tc_frames % tb));
    snprintf(date_str, sizeof(date_str), "%04u-%02u-%02u", take.date[0], take.date[1], take.date[2]);
    const std::string rate_str = std::to_string(take.fps.first) + "/" + std::to_string(take.fps.second);
    const std::string mode = ch == 2 ? "stereo" : ch == 1 ? "mono" : "multi";

    std::vector<uint8_t> fmt;
    put_le(fmt, 1, 2);                              // PCM
    put_le(fmt, ch, 2);
    put_le(fmt, out_rate, 4);
    put_le(fmt, static_cast<uint64_t>(out_rate) * ch * out_bytes, 4);
    put_le(fmt, ch * out_bytes, 2);
    put_le(fmt, out_bits, 2);

    std::vector<uint8_t> bext;
    put_str(bext, "CinePi " + take.folder, 256);                            // Description
    put_str(bext, options_->ucm.value_or("CinePi"), 32);                     // Originator
    put_str(bext, options_->serial, 32);                                     // OriginatorReference
    put_str(bext, date_str, 10);                                             // OriginationDate
    put_str(bext, tc_time, 8);                                               // OriginationTime
    put_le(bext, time_ref & 0xffffffffULL, 4);                               // TimeReferenceLow
    put_le(bext, time_ref >> 32, 4);                                         // TimeReferenceHigh
    put_le(bext, 1, 2);                                                      // Version
    put_str(bext, "", 64 + 10 + 180);                                        // UMID, loudness, reserved
    const std::string history = "A=PCM,F=" + std::to_string(out_rate) + ",W=" +
                                std::to_string(out_bits) + ",M=" + mode + ",T=CinePi\r\n";
    bext.insert(bext.end(), history.begin(), history.end());

    std::ostringstream ix;
    ix << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<BWFXML>\n"
       << "<IXML_VERSION>1.5</IXML_VERSION>\n<PROJECT>CinePi</PROJECT>\n"
       << "<SCENE>" << take.folder << "</SCENE>\n<TAPE>CINEPI</TAPE>\n<CIRCLED>TRUE</CIRCLED>\n"
       << "<SPEED>\n<MASTER_SPEED>" << rate_str << "</MASTER_SPEED>\n"
       << "<CURRENT_SPEED>" << rate_str << "</CURRENT_SPEED>\n"
       << "<TIMECODE_RATE>" << rate_str << "</TIMECODE_RATE>\n<TIMECODE_FLAG>NDF</TIMECODE_FLAG>\n"
       << "<FILE_SAMPLE_RATE>" << out_rate << "</FILE_SAMPLE_RATE>\n"
       << "<AUDIO_BIT_DEPTH>" << out_bits << "</AUDIO_BIT_DEPTH>\n"
       << "<DIGITIZER_SAMPLE_RATE>" << out_rate << "</DIGITIZER_SAMPLE_RATE>\n"
       << "<TIMESTAMP_SAMPLES_SINCE_MIDNIGHT_HI>" << (time_ref >> 32) << "</TIMESTAMP_SAMPLES_SINCE_MIDNIGHT_HI>\n"
       << "<TIMESTAMP_SAMPLES_SINCE_MIDNIGHT_LO>" << (time_ref & 0xffffffffULL) << "</TIMESTAMP_SAMPLES_SINCE_MIDNIGHT_LO>\n"
       << "<TIMESTAMP_SAMPLE_RATE>" << out_rate << "</TIMESTAMP_SAMPLE_RATE>\n</SPEED>\n"
       << "<TRACK_LIST>\n<TRACK_COUNT>" << ch << "</TRACK_COUNT>\n";
    for (int c = 0; c < ch; ++c)
        ix << "<TRACK><CHANNEL_INDEX>" << c + 1 << "</CHANNEL_INDEX><INTERLEAVE_INDEX>" << c + 1
           << "</INTERLEAVE_INDEX><NAME>" << (ch == 2 ? (c ? "R" : "L") : ("Ch" + std::to_string(c + 1)))
           << "</NAME></TRACK>\n";
    ix << "</TRACK_LIST>\n</BWFXML>\n";
    const std::string ixml = ix.str();

    auto chunk_total = [](uint64_t size) { return 8 + size + (size & 1); };
    const uint64_t riff_size = 4 + chunk_total(fmt.size()) + chunk_total(bext.size()) +
                               chunk_total(ixml.size()) + chunk_total(data_size);
    if (riff_size > 0xffffffffULL) {
        console->error("finalise({}): take is too long for a WAV file; keeping {}", take.folder, take.capture_path);
        ::close(fd);
        return;
    }

    // With noise reduction on, the main WAV is the cleaned one and the
    // conform alone goes to audio_unprocessed/, so it's never destructive.
    const bool denoise = take.noise_reduction_db > 0.0;
    const std::string dir = std::filesystem::path(take.wav_path).parent_path().string();
    const std::string unproc_path = dir + "/audio_unprocessed/" + take.folder + ".wav";
    struct Out { std::string final_path, tmp_path; FILE *f = nullptr; };
    std::vector<Out> outs;
    outs.push_back({ take.wav_path, take.wav_path + ".tmp" });
    if (denoise) {
        std::filesystem::create_directories(dir + "/audio_unprocessed");
        outs.push_back({ unproc_path, unproc_path + ".tmp" });
    }

    std::vector<uint8_t> hdr;
    auto chunk = [&](const char *id, const void *p, uint64_t size) {
        hdr.insert(hdr.end(), id, id + 4);
        put_le(hdr, size, 4);
        const uint8_t *b = static_cast<const uint8_t *>(p);
        hdr.insert(hdr.end(), b, b + size);
        if (size & 1) hdr.push_back(0);
    };
    hdr.insert(hdr.end(), {'R', 'I', 'F', 'F'});
    put_le(hdr, riff_size, 4);
    hdr.insert(hdr.end(), {'W', 'A', 'V', 'E'});
    chunk("fmt ", fmt.data(), fmt.size());
    chunk("bext", bext.data(), bext.size());
    chunk("iXML", ixml.data(), ixml.size());
    hdr.insert(hdr.end(), {'d', 'a', 't', 'a'});
    put_le(hdr, data_size, 4);

    bool io_ok = true;
    for (auto &o : outs) {
        o.f = fopen(o.tmp_path.c_str(), "wb");
        if (!o.f) {
            console->error("finalise({}): can't write {}", take.folder, o.tmp_path);
            io_ok = false;
        } else {
            io_ok = io_ok && fwrite(hdr.data(), 1, hdr.size(), o.f) == hdr.size();
        }
    }

    const double full_scale_in = in_bytes == 2 ? 32768.0 : in_bytes == 3 ? 8388608.0 : 2147483648.0;
    const double full_scale_out = out_bits == 16 ? 32768.0 : 8388608.0;
    std::vector<uint8_t> obuf;
    auto write_pcm = [&](FILE *f, const float *v, size_t count) {
        obuf.resize(count * out_bytes);
        uint8_t *o = obuf.data();
        for (size_t i = 0; i < count; ++i) {
            int64_t q = std::llround(static_cast<double>(v[i]) * full_scale_out);
            q = std::clamp<int64_t>(q, static_cast<int64_t>(-full_scale_out), static_cast<int64_t>(full_scale_out) - 1);
            for (int b = 0; b < out_bytes; ++b)
                *o++ = static_cast<uint8_t>(static_cast<uint64_t>(q) >> (8 * b));
        }
        return fwrite(obuf.data(), 1, obuf.size(), f) == obuf.size();
    };

    std::unique_ptr<NoiseReducer> nr;
    if (denoise)
        nr = std::make_unique<NoiseReducer>(ch, out_rate, take.noise_reduction_db);
    std::vector<float> cleaned;

    // Resample block by block.
    const auto &table = sinc_table();
    constexpr int64_t BLOCK = 8192;
    std::vector<double> pos(BLOCK);
    std::vector<float> in, conformed;
    std::vector<uint8_t> raw;

    for (int64_t n0 = 0; n0 < out_frames && io_ok; n0 += BLOCK) {
        const int64_t nb = std::min(BLOCK, out_frames - n0);
        for (int64_t i = 0; i < nb; ++i)
            pos[i] = src_pos(n0 + i);
        const int64_t lo = static_cast<int64_t>(std::floor(pos[0])) - kHalf;
        const int64_t hi = static_cast<int64_t>(std::floor(pos[nb - 1])) + kHalf + 1;
        const int64_t span = hi - lo + 1;

        in.assign(span * ch, 0.0f);
        const int64_t r0 = std::max<int64_t>(lo, 0), r1 = std::min<int64_t>(hi, in_frames - 1);
        if (r1 >= r0) {
            raw.resize((r1 - r0 + 1) * frame_bytes);
            ssize_t got = pread(fd, raw.data(), raw.size(), static_cast<off_t>(r0) * frame_bytes);
            const int64_t got_frames = got > 0 ? got / frame_bytes : 0;
            for (int64_t f = 0; f < got_frames; ++f) {
                for (int c = 0; c < ch; ++c) {
                    const uint8_t *s = &raw[(f * ch + c) * in_bytes];
                    int32_t v;
                    if (in_bytes == 2)
                        v = static_cast<int16_t>(s[0] | (s[1] << 8));
                    else if (in_bytes == 3)
                        v = static_cast<int32_t>((static_cast<uint32_t>(s[0]) << 8) | (static_cast<uint32_t>(s[1]) << 16) |
                                                 (static_cast<uint32_t>(s[2]) << 24)) >> 8;
                    else
                        v = static_cast<int32_t>(static_cast<uint32_t>(s[0]) | (static_cast<uint32_t>(s[1]) << 8) |
                                                 (static_cast<uint32_t>(s[2]) << 16) | (static_cast<uint32_t>(s[3]) << 24));
                    in[(f + r0 - lo) * ch + c] = static_cast<float>(v / full_scale_in);
                }
            }
        }

        conformed.resize(nb * ch);
        for (int64_t i = 0; i < nb; ++i) {
            const double x = pos[i];
            const int64_t xi = static_cast<int64_t>(std::floor(x));
            const double pf = (x - xi) * kPhases;
            const int ph = std::min(static_cast<int>(pf), kPhases - 1);
            const float a = static_cast<float>(pf - ph);
            const float *w0 = &table[ph * kTaps];
            const float *w1 = w0 + kTaps;
            const int64_t base = xi - (kHalf - 1) - lo;
            for (int c = 0; c < ch; ++c) {
                double acc = 0.0;
                for (int j = 0; j < kTaps; ++j) {
                    const float w = w0[j] + a * (w1[j] - w0[j]);
                    acc += w * in[(base + j) * ch + c];
                }
                conformed[i * ch + c] = static_cast<float>(acc);
            }
        }

        if (denoise) {
            io_ok = write_pcm(outs[1].f, conformed.data(), conformed.size());
            nr->process(conformed.data(), nb, cleaned);
            io_ok = io_ok && write_pcm(outs[0].f, cleaned.data(), cleaned.size());
            cleaned.clear();
        } else {
            io_ok = write_pcm(outs[0].f, conformed.data(), conformed.size());
        }
    }
    if (denoise && io_ok) {
        nr->flush(cleaned);
        io_ok = write_pcm(outs[0].f, cleaned.data(), cleaned.size());
    }
    for (auto &o : outs) {
        if (!o.f) continue;
        if (data_size & 1)
            fputc(0, o.f);
        io_ok = (fclose(o.f) == 0) && io_ok;
    }
    ::close(fd);

    if (!io_ok) {
        console->error("finalise({}): writing the WAV failed; keeping {}", take.folder, take.capture_path);
        for (auto &o : outs)
            std::filesystem::remove(o.tmp_path);
        return;
    }
    for (auto &o : outs)
        std::filesystem::rename(o.tmp_path, o.final_path);
    std::filesystem::remove(take.capture_path);

    const double sensor_fps = 1e9 / t_frame;
    console->info("finalise({}): {} frames, {} samples, TC {} @ {}; sensor {:.4f} fps, audio clock {:+.1f} ppm, "
                  "conform ratio {:.6f}, frame 0 = capture +{:.1f} ms, {} drop(s), timestamp jitter {:.2f} ms, offset {:+.1f} ms",
                  take.folder, nfr, out_frames, tc_full, rate_str, sensor_fps,
                  (nominal_ns / ns_per_sample - 1.0) * 1e6, ratio, first_src * 1e3 / take.rate,
                  seg_start.size() - 1, jitter / 1e6, take.sync_offset_ms);
    if (denoise)
        console->info("finalise({}): noise reduction up to {:.0f} dB, average {:.1f} dB; unprocessed copy in audio_unprocessed/",
                      take.folder, take.noise_reduction_db, nr->averageGainDb());
}

/* ─────────────────────────────── housekeeping ─────────────────────────────── */

void CinePISound::soundThread() {
    detectRecordingDevices();
    if (canRecordAudio)
        parseHardwareParams();
    if (!canRecordAudio)
        console->warn("start(): no usable microphone yet; waiting for one to appear");
    init_udev();

    while (!abortThread_) {
        std::unique_ptr<Take> job;
        {
            std::unique_lock<std::mutex> lk(queue_mutex_);
            queue_cv_.wait_for(lk, std::chrono::milliseconds(50),
                               [this] { return abortThread_ || !finalise_queue_.empty(); });
            if (!finalise_queue_.empty()) {
                job = std::move(finalise_queue_.front());
                finalise_queue_.pop_front();
                finalising_ = true;
            }
        }
        if (job) {
            try {
                finalise(*job);
            } catch (const std::exception &e) {
                console->error("finalise({}) failed: {}", job->folder, e.what());
            }
            std::lock_guard<std::mutex> lk(queue_mutex_);
            finalising_ = false;
        }

        if (udev_fd < 0)
            continue;
        fd_set fds;
        struct timeval tv {0, 0};
        FD_ZERO(&fds);
        FD_SET(udev_fd, &fds);
        if (select(udev_fd + 1, &fds, NULL, NULL, &tv) > 0 && FD_ISSET(udev_fd, &fds)) {
            struct udev_device *dev = udev_monitor_receive_device(udev_mon);
            if (dev) {
                const char *sys = udev_device_get_sysname(dev);
                const char *act = udev_device_get_action(dev);
                std::string device = sys ? sys : "";
                std::string action = act ? act : "";
                if ((action == "change" || action == "remove") && device.find("card") != std::string::npos) {
                    console->info("Sound card {}: {}; re-probing", action, device);
                    detectRecordingDevices();
                    if (canRecordAudio) {
                        parseHardwareParams();
                    } else {
                        reopen_ = true;
                    }
                }
                udev_device_unref(dev);
            }
        }
    }
}

void CinePISound::init_udev() {
    udev = udev_new();
    if (!udev) {
        console->error("Can't create udev");
        return;
    }

    udev_mon = udev_monitor_new_from_netlink(udev, "udev");
    udev_monitor_filter_add_match_subsystem_devtype(udev_mon, "sound", NULL);
    udev_monitor_enable_receiving(udev_mon);
    udev_fd = udev_monitor_get_fd(udev_mon);
}
