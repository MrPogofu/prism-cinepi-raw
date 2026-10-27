#pragma once

#include <atomic>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <stdint.h>
#include <thread>
#include <chrono>

//external dependancies
#include <sw/redis++/redis++.h>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <json/json.h>

//cinepi
#include "cinepi_recorder.hpp"
#include "cinepi_frameinfo.hpp"
#include "cinepi_state.hpp"
// #include "raw_options.hpp"
#include "cinepi_options.hpp"

#include "dng_encoder.hpp"
#include "utils.hpp"

#define CHANNEL_CONTROLS "cp_controls"
#define CHANNEL_STATS "cp_stats"
#define CHANNEL_HISTOGRAM "cp_histogram"

#define REDIS_DEFAULT "redis://127.0.0.1:6379/0"

using namespace sw::redis;

class CinePIController : public CinePIState
{
    public:
        CinePIController(CinePIRecorder *app)
            : CinePIState(),
            folderOpen(false),
            cameraRunning(false),
            trigger_(0),
            cameraInit_(true),
            app_(app),
            options_(app->GetOptions()),
            abortThread_(false)
        {
            console = spdlog::stdout_color_mt("cinepi_controller");
        };
        ~CinePIController() {
            abortThread_ = true;
            main_thread_.join();
        };

        bool buffer_size_sent_ = false;

        // Last ISO change, for the control-latency log in process():
        // steady_clock ns when it was set (0 = none pending) and its gain.
        std::atomic<int64_t> gain_set_ns_{0};
        std::atomic<float> gain_target_{0.f};

        // Live stats go to Redis at most this often (see process()).
        static constexpr std::chrono::milliseconds kStatsInterval{100};
        std::chrono::steady_clock::time_point last_stats_pub_{};
        unsigned int last_stats_frames_ = 0;
        uint64_t last_stats_lost_ = 0;

        void start(){
            redis_ = std::make_unique<sw::redis::Redis>(options_->redis.value_or(REDIS_DEFAULT));
            console->debug(redis_->ping());
            main_thread_ = std::thread(std::bind(&CinePIController::mainThread, this));
        }

        void sync();

               /* -------------------------------------------------------------
        *  announceReady()
        *  – write a one-shot “cinepi_ready_camX = 1” key to Redis
        *    the *first* time it is called; subsequent calls are NOPs.
        * ----------------------------------------------------------- */
       void announceReady(const std::string &key)
       {
           if (!ready_announced_ && redis_)          // only once
           {
               redis_->set(key, "1");               // value must be a string
               ready_announced_ = true;
           }
       }

       [[nodiscard]] bool readyAnnounced() const noexcept
       { return ready_announced_; }

        void setShutterAngle(float angle){
            shutter_angle_ = angle;
            shutter_speed_ = 1.0 / ((framerate_ * 360.0) / shutter_angle_);
            uint64_t shutterTime = shutter_speed_ * 1e+6;
            libcamera::ControlList cl;
            cl.set(libcamera::controls::ExposureTime, shutterTime);
            app_->SetControls(cl);
        }

        void process(CompletedRequestPtr &completed_request);
        void process_stream_info(libcamera::StreamConfiguration const &cfg){

            Json::Value data;
            data["streamConfig"] = cfg.toString();
            redis_->publish(CHANNEL_STATS,  data.toStyledString());

            redis_->set(CONTROL_KEY_WIDTH, std::to_string(cfg.size.width));
            redis_->set(CONTROL_KEY_HEIGHT, std::to_string(cfg.size.height));
        }

        bool folderOpen;
        bool cameraRunning;

        /* End the take from this side (buffer full, disk write failed,
         * shutdown). Writes is_recording=0 the way cinemate does, so the
         * control handler raises the normal stop edge and the usual stop
         * path (audio, clip number, folder) runs on the next frame, and
         * cinemate's own state follows. The reason is left in rec_error
         * for cinemate to show. */
        void abortRecording(const std::string &reason)
        {
            console->error("Stopping the take: {}", reason);
            try {
                redis_->set("rec_error", reason);
                redis_->publish("cp_controls", "rec_error");
                redis_->set("is_recording", "0");
                redis_->publish("cp_controls", "is_recording");
            } catch (const std::exception &e) {
                console->error("abortRecording(): Redis unavailable: {}", e.what());
                trigger_ = -1;
            }
        }

        /* Stop immediately without waiting for the Redis round trip; for
         * shutdown, where there is no next frame. Returns -1 if a take was
         * running (same meaning as triggerRec()), else 0. */
        int forceStop()
        {
            if (!is_recording_ && !folderOpen)
                return 0;
            setRecording(false);
            is_recording_  = false;
            baseline_flag_ = 0;
            clip_number_++;
            folderOpen     = false;
            try {
                redis_->set("is_recording", "0");
                redis_->publish("cp_controls", "is_recording");
            } catch (...) {}
            return -1;
        }

        bool configChanged(){
            bool c = cameraInit_;
            cameraInit_ = false;
            return c;
        }

    int triggerRec()
    {
        /* ── 0.  Bail out early if no medium mounted. ──────────────────────── */
        if (!disk_mounted(options_))
            return 0;

        /* helper: guarantee we have a writable directory (race-safe) */
        auto ensure_folder = [this]()
        {
            if (!folderOpen)                                            // first cam
                folderOpen = create_clip_folder(app_->GetOptions(),
                                                getClipNumber());
            /*  after the change in utils.cpp create_clip_folder() now returns
                true even if the directory already exists, so the second camera
                will immediately get folderOpen == true as well. */
        };

        /* ── 1. EDGE-trigger coming from UI / GPIO ─────────────────────────── */
        if (trigger_ != 0)
        {
            int state = trigger_;
            trigger_  = 0;                          // consume edge

            if (state > 0)                          /* ↑ start */
            {
                ensure_folder();
                setRecording(true);
                is_recording_  = true;
                baseline_flag_ = 1;                 // keep level in sync
                return +1;
            }
            if (state < 0)                          /* ↓ stop  */
            {
                setRecording(false);
                is_recording_  = false;
                baseline_flag_ = 0;
                clip_number_++;                     // next take → new folder
                folderOpen     = false;
                return -1;
            }
        }

        /* ── 2.  Safety-net: act on Redis level changes only. ─────────────── */
        int rec_flag = 0;
        if (auto v = redis_->get("is_recording"); v && !v->empty())
            rec_flag = std::stoi(*v);               // 0 or 1

        /* ── first invocation: establish baseline, possibly join late. ────── */
        static bool first_call = true;
        if (first_call)
        {
            baseline_flag_ = rec_flag;
            first_call     = false;

            if (rec_flag && !is_recording_)         // already rolling → join
            {
                ensure_folder();
                setRecording(true);
                is_recording_ = true;
                return +1;
            }
            return 0;
        }

        /* ── subsequent calls: react only on transitions. ─────────────────── */
        if (rec_flag != baseline_flag_)
        {
            baseline_flag_ = rec_flag;

            if (rec_flag && !is_recording_)         /* rising edge → start */
            {
                console->info("Safety-net started recording (late-join).");
                ensure_folder();
                setRecording(true);
                is_recording_ = true;
                return +1;
            }
            if (!rec_flag && is_recording_)         /* falling edge → stop */
            {
                console->info("Safety-net stopped recording (others stopped).");
                setRecording(false);
                is_recording_ = false;
                clip_number_++;                     // prepare for next take
                folderOpen     = false;
                return -1;
            }
        }

        return 0;                                   // steady state, nothing to do
    }

    /* The frame rate the operator picked, as a rational, for the DNG
     * FrameRate tag, the timecode base and the audio conform.
     *
     * Cinemate sends the sensor a slightly different rate (fps × a
     * per-sensor correction factor) and keeps the operator's choice in
     * fps_user. Rates within 0.2% of a standard rate snap to it, so
     * 23.976 comes out as exactly 24000/1001. */
    std::pair<int32_t, int32_t> nominalFrameRate()
    {
        double fps = 0.0;
        try {
            if (auto v = redis_->get("fps_user"); v && !v->empty())
                fps = std::stod(*v);
        } catch (...) {}
        if (fps <= 0.0)
            fps = options_->framerate.value_or(24.0);

        static const std::pair<int32_t, int32_t> standard[] = {
            {24000, 1001}, {24, 1}, {25, 1}, {30000, 1001}, {30, 1},
            {48000, 1001}, {48, 1}, {50, 1}, {60000, 1001}, {60, 1},
        };
        std::pair<int32_t, int32_t> best{0, 0};
        double best_err = 0.002;
        for (const auto &r : standard)
        {
            double err = std::abs(fps / (double(r.first) / r.second) - 1.0);
            if (err < best_err) { best_err = err; best = r; }
        }
        if (best.first)
            return best;
        return { static_cast<int32_t>(std::lround(fps * 1000.0)), 1000 };
    }

    /* Extra delay (ms) applied to the audio when it is conformed to the
     * frames; positive moves the sound later. Set in Redis as
     * audio_sync_offset_ms after checking a clap. */
    double audioSyncOffsetMs()
    {
        try {
            if (auto v = redis_->get("audio_sync_offset_ms"); v && !v->empty())
                return std::stod(*v);
        } catch (...) {}
        return 0.0;
    }

    /* Most the noise reducer may cut any band by, in dB (0 = off). The
     * on/off switch is audio_noise_reduction (cinemate's toggle, on unless
     * set to 0); the strength is audio_noise_reduction_db, 12 unless set. */
    double audioNoiseReductionDb()
    {
        try {
            if (auto on = redis_->get("audio_noise_reduction"); on && *on == "0")
                return 0.0;
        } catch (...) {}
        try {
            if (auto v = redis_->get("audio_noise_reduction_db"); v && !v->empty())
                return std::clamp(std::stod(*v), 0.0, 30.0);
        } catch (...) {}
        return 12.0;
    }


    protected:

    private:
        // void getAllKeysAndValuesFromRedis() {
        //     // Fetch all keys.
        //     std::vector<OptionalString> keys;
        //     redis_->command("keys","*", std::back_inserter(keys));

        //     for (const auto &key : keys) {
        //         console->critical("{}",*key);
        //         auto value = redis_->get(*key);
        //         if (value && key) {
        //             allData[*key] = *value;
        //         }
        //     }
        // }

        bool ready_announced_ = false;

        int baseline_flag_{0};          // remembers last seen is_recording level

        std::shared_ptr<spdlog::logger> console;

        void mainThread();

        int trigger_;

        bool cameraInit_;

        CinePIRecorder *app_;

        // RawOptions *options_;
        CinePiOptions *options_;


        std::unique_ptr<sw::redis::Redis> redis_;

        Json::Value allData;

        bool abortThread_;
        std::thread main_thread_;
};