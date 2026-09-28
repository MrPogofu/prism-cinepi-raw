#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <alsa/asoundlib.h>
#include <libudev.h>

#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include "cinepi_recorder.hpp"
#include "raw_options.hpp"

/* Audio for a take, kept in sync with the DNG frames.
 *
 * The microphone is captured continuously through ALSA, and every block
 * that arrives is stamped with CLOCK_MONOTONIC, the clock libcamera's
 * SensorTimestamp uses for the frames. A take's audio (plus a second of
 * pre-roll and half a second of post-roll) is spooled to a capture file.
 * When the take ends, the capture is conformed to the frames: resampled
 * so the WAV starts on the first frame and runs exactly as long as the
 * frames do at their nominal rate. That takes out both the sensor
 * running a little off its nominal rate and the audio clock drifting
 * against the system clock. The WAV gets BWF timecode matching the
 * first DNG's.
 */
class CinePISound {
public:
    CinePISound(CinePIRecorder *app);
    ~CinePISound();

    void start();

    // Both run on the event loop, in the iteration a take starts / stops.
    void record_start();
    void record_stop(const std::vector<int64_t> &frame_ts_ns,
                     std::pair<int32_t, int32_t> nominal_fps,
                     int64_t tc_start_frames, int tc_base,
                     const std::array<uint16_t, 3> &date,
                     double sync_offset_ms,
                     double noise_reduction_db);

    // Block until every stopped take has been through post-roll and been
    // conformed and written, or the timeout runs out. For shutdown: the
    // capture and finalise threads keep running meanwhile. Returns false
    // on timeout.
    bool drain(std::chrono::milliseconds timeout);

private:
    struct TimePoint { int64_t sample; int64_t t_ns; };

    struct Take {
        std::string folder;
        std::string wav_path;
        std::string capture_path;
        FILE *capture = nullptr;         // only touched by the writer thread
        bool capture_failed = false;
        std::vector<uint8_t> pending;    // captured, not yet written (state_mutex_)
        int64_t file_start_sample = 0;   // stream sample index of the file's first frame
        int64_t stop_deadline_ns = 0;    // 0 while the take is still rolling
        std::vector<TimePoint> points;

        // Filled in by record_stop()
        std::vector<int64_t> frame_ts_ns;
        std::pair<int32_t, int32_t> fps{24, 1};
        int64_t tc_start_frames = -1;
        int tc_base = 24;
        std::array<uint16_t, 3> date{};
        double sync_offset_ms = 0.0;
        double noise_reduction_db = 0.0;

        // Capture format
        std::string format;
        int channels = 0;
        int rate = 0;
    };

    void soundThread();
    void captureThread();
    bool openPcm();
    void closePcm();
    void onAudio(const uint8_t *data, int64_t frames, int64_t now_ns, int64_t delay);
    void closeTake(int64_t now_ns);
    void writerThread();
    void finalise(Take &take);

    void init_udev();
    void detectRecordingDevices();
    void parseHardwareParams();
    bool tryAudioConfig(const std::string& device, const std::string& format, int channels, int rate);
    void publishMicSelection();
    std::vector<std::string> parseArecordAliases();


    std::shared_ptr<spdlog::logger> console;
    CinePIRecorder *app_;
    RawOptions *options_;

    // Selected capture device (guarded by cfg_mutex_)
    std::mutex cfg_mutex_;
    std::string audioFormat;
    int audioChannels;
    int audioSampleRate;
    std::string defaultDevice;
    std::atomic<bool> canRecordAudio;
    std::atomic<bool> reopen_{false};

    // Capture state (guarded by state_mutex_)
    std::mutex state_mutex_;
    snd_pcm_t *pcm_ = nullptr;
    std::string stream_format_;          // format of the open stream
    int stream_channels_ = 0;
    int stream_rate_ = 0;
    int64_t total_samples_ = 0;          // frames delivered into the stream so far
    std::vector<uint8_t> ring_;          // last PREROLL of audio
    int64_t ring_frames_ = 0;            // valid frames in ring_
    int64_t ring_pos_ = 0;               // next write position (frames)
    std::deque<TimePoint> recent_points_;
    std::unique_ptr<Take> take_;
    std::vector<std::unique_ptr<Take>> closing_;   // stopped, still being written
    bool start_requested_ = false;
    std::string pending_folder_;
    bool xrun_ = false;

    // Finished takes waiting to be conformed
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    std::deque<std::unique_ptr<Take>> finalise_queue_;
    bool finalising_ = false;            // a take is being conformed (queue_mutex_)

    std::atomic<bool> abortThread_;
    std::thread sound_thread_;
    std::thread capture_thread_;
    std::thread writer_thread_;
    std::condition_variable writer_cv_;

    struct udev *udev;
    struct udev_monitor *udev_mon;
    int udev_fd;
};
