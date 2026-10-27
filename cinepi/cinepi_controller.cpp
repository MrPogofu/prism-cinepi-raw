#include "cinepi_controller.hpp"
#include "cdng_codec.hpp"
#include "preview/preview.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

using namespace std;
using namespace std::chrono;

#define CP_DEF_WIDTH 1920
#define CP_DEF_HEIGHT 1080
#define CP_DEF_FRAMERATE 30
#define CP_DEF_ISO 400
#define CP_DEF_SHUTTER 50
#define CP_DEF_AWB 1
#define CP_DEF_COMPRESS 0
#define CP_DEF_THUMBNAIL 1
#define CP_DEF_THUMBNAIL_SIZE 3

void CinePIController::sync(){
    // getAllKeysAndValuesFromRedis();

    auto pipe = redis_->pipeline();
    auto pipe_replies = pipe.get(CONTROL_KEY_WIDTH)
                            .get(CONTROL_KEY_HEIGHT)
                            .get(CONTROL_KEY_FRAMERATE)
                            .get(CONTROL_KEY_ISO)
                            .get(CONTROL_KEY_SHUTTER_SPEED)
                            .get(CONTROL_KEY_WB)
                            .get(CONTROL_KEY_COLORGAINS)
                            .get(CONTROL_KEY_COMPRESSION)
                            .get(CONTROL_KEY_THUMBNAIL)
                            .get(CONTROL_KEY_THUMBNAIL_SIZE)
                            .get("log_level")
                            .get("ucm")
                            .get("mic_gain")
                            .get(CONTROL_KEY_ZOOM)
                            .get(CONTROL_KEY_SHUTTER_ANGLE)
                            .exec();

    auto width = pipe_replies.get<OptionalString>(0);
    if(width){
        width_ = stoi(*width);
    }else{
        width_ = CP_DEF_WIDTH;
        redis_->set(CONTROL_KEY_WIDTH, to_string(width_));
    }

    console->critical(1);
        
    auto height = pipe_replies.get<OptionalString>(1);
    if(height){
        height_ = stoi(*height);
    }else{
        height_ = CP_DEF_HEIGHT;
        redis_->set(CONTROL_KEY_HEIGHT, to_string(height_)); 
    }

    console->critical(2);

    auto framerate = pipe_replies.get<OptionalString>(2);
    if(framerate){
        framerate_ = stof(*framerate);   // fractional, e.g. 23.9856 (stoi made it 23)
    }else{
        framerate_ = CP_DEF_FRAMERATE;
        redis_->set(CONTROL_KEY_FRAMERATE, to_string(framerate_)); 
    }

    console->critical(3);

    auto iso = pipe_replies.get<OptionalString>(3);
    if(iso){
        iso_ = stoi(*iso)/100;
    }else{
        iso_ = CP_DEF_ISO;
        redis_->set(CONTROL_KEY_ISO, to_string(iso_)); 
    }

    console->critical(4);

    auto shutter_speed = pipe_replies.get<OptionalString>(4);
    if(shutter_speed){
        shutter_speed_ = stoi(*shutter_speed);
    }else{
        shutter_speed_ = CP_DEF_SHUTTER;
        redis_->set(CONTROL_KEY_SHUTTER_SPEED, to_string(shutter_speed_)); 
    }

    console->critical(5);

    auto awb = pipe_replies.get<OptionalString>(5);
    if(awb){
        awb_ = stoi(*awb);
    }else{
        awb_ = CP_DEF_AWB;
        redis_->set(CONTROL_KEY_WB, to_string(awb_)); 
    }

    console->critical(6);
    
    auto compress = pipe_replies.get<OptionalString>(7);
    if(compress){
        compression_ = stoi(*compress);
    }else{
        compression_ = CP_DEF_COMPRESS;
        redis_->set(CONTROL_KEY_COMPRESSION, to_string(compression_));
    }

    /* where cinemate's COMP shows a lossy ratio falling back to lossless */
    redis_->set("lossy_max_mpx", "3:" + to_string(cdng::lossyMaxMpx(3)) + ",5:" +
                to_string(cdng::lossyMaxMpx(5)) + ",7:" + to_string(cdng::lossyMaxMpx(7)));

    console->critical(7);

    char *ptr = strtok(&(*pipe_replies.get<OptionalString>(6))[0], ",");
    uint8_t i = 0;
    while(ptr != NULL){
        cg_rb_[i] = (float)stof(ptr);
        i++;
        ptr = strtok(NULL, ",");  
    }

    console->critical(8);

    auto thumbnail = pipe_replies.get<OptionalString>(8);
    if(thumbnail){
        thumbnail_ = stoi(*thumbnail);
    }else{
        thumbnail_ = CP_DEF_THUMBNAIL;
        redis_->set(CONTROL_KEY_THUMBNAIL, to_string(thumbnail_));
    }

    console->critical(9);

    auto thumbnail_size = pipe_replies.get<OptionalString>(9);
    if(thumbnail_size){
        thumbnail_size_ = stoi(*thumbnail_size);
    }else{
        thumbnail_size_ = CP_DEF_THUMBNAIL_SIZE;
        redis_->set(CONTROL_KEY_THUMBNAIL, to_string(thumbnail_size_));
    }

    console->critical(10);

    auto log_level = pipe_replies.get<OptionalString>(10);
    if(log_level){
        spdlog::set_level(spdlog::level::from_str(*log_level));
    }

    console->critical(11);

    auto ucm = pipe_replies.get<OptionalString>(11);
    if(ucm){
        options_->ucm = *ucm;
    }

    console->critical(12);

    auto mic_gain = pipe_replies.get<OptionalString>(12);
    if(mic_gain){
        options_->mic_gain = stoi(*mic_gain);
        system(("amixer -c 1 sset 'Mic' " + *mic_gain + " > /dev/null 2>&1").c_str());
    }

    auto zoom_str = pipe_replies.get<OptionalString>(13);
    if (zoom_str)
            options_->SetZoom(std::stof(*zoom_str));
    else
            redis_->set(CONTROL_KEY_ZOOM, std::to_string(options_->Zoom()));

    auto shutter_angle = pipe_replies.get<OptionalString>(14);
    if(shutter_angle){
        shutter_angle_ = stof(*shutter_angle);
    }else{
        shutter_angle_ = 180.0;
        redis_->set(CONTROL_KEY_SHUTTER_ANGLE, to_string(shutter_angle_));
    }
    shutter_speed_ = 1.0 / ((framerate_ * 360.0) / shutter_angle_);


    console->critical(14);

    // std::unordered_map<std::string, std::string> m;
    // redis_->hgetall("rawCrop", std::inserter(m, m.begin()));

    // options_->rawCrop[0] = std::stoi(m["offset_y_start"]);
    // options_->rawCrop[1] = std::stoi(m["offset_y_end"]);
    // options_->rawCrop[2] = std::stoi(m["offset_x_start"]);
    // options_->rawCrop[3] = std::stoi(m["offset_x_end"]);

    console->critical(15);

    libcamera::ControlList cl;
    cl.set(libcamera::controls::rpi::StatsOutputEnable, true);
    app_->SetControls(cl);

    options_->thumbnail = thumbnail_;
    options_->thumbnailSize = thumbnail_size_;
    
    options_->compression = compression_;
    // options_->width = width_;
    // options_->height = height_;
    options_->framerate = framerate_;
    options_->gain = iso_;
    options_->shutter.set(to_string(shutter_speed_ * 1e+6) + "us");

    options_->awbEn = awb_;
    if(awb_)
        options_->awb_index = 5; // daylight
    else{
        options_->awb_gain_r = cg_rb_[0];
        options_->awb_gain_b = cg_rb_[1];
    }
    
    options_->denoise = "off";
    // options_->lores_width = options_->width >> 3;
    // options_->lores_height = options_->height >> 3;
    options_->mode_string = "0:0:0:0";

}

/* ------------------------------------------------------------------ */
/*  CinePIController::process – v2 (real TOD timestamps)              */
/* ------------------------------------------------------------------ */
void CinePIController::process(CompletedRequestPtr &completed_request)
{
    CinePIFrameInfo info(completed_request->metadata);   // info.ts = ns since boot

    /* ────────────────────────────────────────────────────────────── */
    /*  0. Convert sensor ts → Unix-epoch ns                         */
    /*     Prefer libcamera::controls::FrameWallClock if available.  */
    /* ────────────────────────────────────────────────────────────── */
    uint64_t epoch_ns = 0;                               // ns since 1970-01-01
    if (auto wc = completed_request->metadata.get(controls::FrameWallClock); wc)
    {
        /* FrameWallClock is µs since epoch */
        epoch_ns = static_cast<uint64_t>(*wc) * 1'000ULL;
    }
    else
    {
        /* Derive once-per-run offset between MONOTONIC and REALTIME */
        using clk_sys  = std::chrono::system_clock;

        static bool     have_offset   = false;
        static uint64_t boot0_ns      = 0;               // first sensor ts (ns)
        static int64_t  epoch0_ns     = 0;               // wall clock at that moment

        if (!have_offset)
        {
            boot0_ns  = info.ts;
            epoch0_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             clk_sys::now().time_since_epoch())
                             .count();
            have_offset = true;
        }
        epoch_ns = epoch0_ns + (info.ts - boot0_ns);
    }

    /* ────────────────────────────────────────────────────────────── */
    /*  1. One-off buffer-pool size announcement                     */
    /* ────────────────────────────────────────────────────────────── */
    if (!buffer_size_sent_ && app_->GetEncoder()->initialized())
    {
        redis_->set("buffer_size",
                    std::to_string(app_->GetEncoder()->maxRamBuffers()));
        buffer_size_sent_ = true;
    }

    /* ────────────────────────────────────────────────────────────── */
    /*  1b. Control latency: how long an ISO change took to reach a  */
    /*      frame. Logged once per change; cheap otherwise.          */
    /* ────────────────────────────────────────────────────────────── */
    if (const int64_t set_ns = gain_set_ns_.load(); set_ns)
    {
        auto ag = completed_request->metadata.get(libcamera::controls::AnalogueGain);
        // the sensor applies gain in 0.3 dB (3.5 %) steps: 8x reads 7.94
        const float target = gain_target_.load();
        if (ag && target > 0.f && std::fabs(*ag / target - 1.f) < 0.04f)
        {
            const double ms = (std::chrono::steady_clock::now().time_since_epoch().count() - set_ns) / 1e6;
            console->info("ISO change reached the picture after {:.0f} ms (~{:.1f} frames)",
                          ms, ms * completed_request->framerate / 1000.0);
            gain_set_ns_.store(0);
        }
    }

    /* ────────────────────────────────────────────────────────────── */
    /*  2. Feed encoder with µs-since-epoch (for DNG time-code)      */
    /*     Every frame, whatever happens to the stats below.          */
    /* ────────────────────────────────────────────────────────────── */
    app_->GetEncoder()->setWallClockTimestamp(epoch_ns / 1'000ULL); // µs

    /* ────────────────────────────────────────────────────────────── */
    /*  3. Publish live stats, at most every kStatsInterval           */
    /*                                                                */
    /*  Every publish fans out through CineMate's listener and its    */
    /*  key-change handlers; at 43 fps that was a large share of the  */
    /*  CPU the camera has. A change in the take's lost-frame count   */
    /*  is always sent, so CineMate's DROP alert reacts straight      */
    /*  away. So are a count reset and a take's first frame:          */
    /*  take_still() stops as soon as it sees framecount reach 1.     */
    /* ────────────────────────────────────────────────────────────── */
    const auto now = std::chrono::steady_clock::now();
    const unsigned int frames = app_->GetEncoder()->getFrameCount();
    /* frames the sensor delivered that never reached the take, counted
       from gaps in the sensor timestamps (see DngEncoder::log_ts) */
    const uint64_t lost = app_->GetEncoder()->lostFrames();
    const bool due = lost != last_stats_lost_ || frames < last_stats_frames_ ||
                     (frames > 0 && last_stats_frames_ == 0) ||
                     now - last_stats_pub_ >= kStatsInterval;
    last_stats_frames_ = frames;
    last_stats_lost_ = lost;
    if (!due)
        return;
    last_stats_pub_ = now;

    Json::Value data;
    data["framerate"]  = completed_request->framerate;
    data["colorTemp"]  = info.colorTemp;
    data["focus"]      = info.focus;
    data["frameCount"] = frames;
    data["lostFrames"] = static_cast<Json::UInt64>(lost);
    data["lostTake"]   = app_->GetEncoder()->takeId();
    data["bufferSize"] = app_->GetEncoder()->bufferSize();
    data["timestamp"]  = static_cast<Json::Int64>(epoch_ns);   // ← TOD ns
    redis_->publish(CHANNEL_STATS, data.toStyledString());

    /* cache per-camera timestamp key (TOD ns) */
    const char *ts_key = (options_->CamPort() == "cam1")
                           ? "timestamp_cam1"
                           : "timestamp_cam0";
    redis_->set(ts_key, std::to_string(epoch_ns));

    /* ────────────────────────────────────────────────────────────── */
    /*  4. Keep last encoder BCD time-code in Redis                  */
    /* ────────────────────────────────────────────────────────────── */
    auto &tc_bcd = app_->GetEncoder()->originationTimeCode;

    int hh = ((tc_bcd[3] >> 4) & 0xF) * 10 + (tc_bcd[3] & 0xF);
    int mm = ((tc_bcd[2] >> 4) & 0xF) * 10 + (tc_bcd[2] & 0xF);
    int ss = ((tc_bcd[1] >> 4) & 0xF) * 10 + (tc_bcd[1] & 0xF);
    int ff = ((tc_bcd[0] >> 4) & 0xF) * 10 + (tc_bcd[0] & 0xF);

    std::ostringstream tc;
    tc << std::setw(2) << std::setfill('0') << hh << ':'
       << std::setw(2) << mm << ':'
       << std::setw(2) << ss << ':'
       << std::setw(2) << ff;

    const char *tc_key = (options_->CamPort() == "cam1") ? "tc_cam1" : "tc_cam0";
    redis_->set(tc_key, tc.str());
}


void CinePIController::mainThread(){
    // spdlog::set_level(spdlog::level::debug); 
    console->info("CinePIController Started!");
    auto sub = redis_->subscriber();

    using MessageHandler = std::function<void(const std::optional<std::string>&)>;

    std::unordered_map<std::string, MessageHandler> handlers = {
        { CONTROL_KEY_RAW_CROP, [this](const std::optional<std::string>& r) {
            std::unordered_map<std::string, std::string> m;
            redis_->hgetall("rawCrop", std::inserter(m, m.begin()));

            options_->rawCrop[0] = std::stoi(m["offset_y_start"]);
            options_->rawCrop[1] = std::stoi(m["offset_y_end"]);
            options_->rawCrop[2] = std::stoi(m["offset_x_start"]);
            options_->rawCrop[3] = std::stoi(m["offset_x_end"]);
        }},
        
        { CONTROL_KEY_RECORD, [this](const std::optional<std::string> &r) {
            if (!r) return;

            bool level = std::stoi(*r);

            if (level != is_recording_) {
                trigger_ = level ? +1 : -1;
            } else {
                trigger_ = 0;
            }

            is_recording_ = level;
        }},


        // { CONTROL_KEY_RECORD, [this](const std::optional<std::string> &r) {
        //     if (!r) return;                               // nothing to do

        //     bool level = std::stoi(*r);                   // 0 or 1

        //     /* ● rise --------------------------------------------------------- */
        //     if (level && !is_recording_)                  // 0 → 1
        //         trigger_ = +1;

        //     /* ● fall --------------------------------------------------------- */
        //     else if (!level && is_recording_)             // 1 → 0
        //         trigger_ = -1;

        //     /* ● duplicate write – ignore ------------------------------------ */
        //     else
        //         trigger_ = 0;

        //     /* finally remember the level we’re in */
        //     is_recording_ = level;
        // }},

            
        { CONTROL_KEY_ISO, [this](const std::optional<std::string>& r) {
            if(r) {
                iso_ = (unsigned int)(stoi(*r)/100.0);
                libcamera::ControlList cl;
                cl.set(libcamera::controls::AnalogueGain, iso_);
                app_->SetControls(cl);
                gain_target_.store(static_cast<float>(iso_));
                gain_set_ns_.store(std::chrono::steady_clock::now().time_since_epoch().count());
            }
        }},
        { CONTROL_KEY_WB, [this](const std::optional<std::string>& r) {
            if(r) {
                awb_ = (unsigned int)(stoi(*r));
                libcamera::ControlList cl;
                cl.set(libcamera::controls::AwbEnable, awb_);
                app_->SetControls(cl);
            }
        }},
        { CONTROL_KEY_COLORGAINS, [this](const std::optional<std::string>& r) {
            if(r) {
                libcamera::ControlList cl;
                cl.set(libcamera::controls::AwbEnable, false);
                app_->SetControls(cl);
                std::string cg_rb_s = *r;
                char *ptr = strtok(&cg_rb_s[0], ",");
                uint8_t i = 0;
                while(ptr != NULL){
                    cg_rb_[i] = (float)stof(ptr);
                    i++;
                    ptr = strtok(NULL, ",");
                }
                cl.set(libcamera::controls::ColourGains, libcamera::Span<const float, 2>({ cg_rb_[0], cg_rb_[1] }));
                app_->SetControls(cl);
            }
        }},
        { CONTROL_KEY_SHUTTER_ANGLE, [this](const std::optional<std::string>& r) {
            if(r) {
                shutter_angle_ = stof(*r);
                shutter_speed_ = 1.0 / ((framerate_ * 360.0) / shutter_angle_);
                uint64_t shutterTime = shutter_speed_ * 1e+6;
                libcamera::ControlList cl;
                cl.set(libcamera::controls::ExposureTime, shutterTime);
                app_->SetControls(cl);
            }
        }},
        { CONTROL_KEY_SHUTTER_SPEED, [this](const std::optional<std::string>& r) {
            if(r) {
                shutter_speed_ = stof(*r);
                uint64_t shutterTime = shutter_speed_ * 1e+3;
                libcamera::ControlList cl;
                cl.set(libcamera::controls::ExposureTime, shutterTime);
                app_->SetControls(cl);
            }
        }},
        { CONTROL_KEY_WIDTH, [this](const std::optional<std::string>& r) {
            if(r) {
                width_ = (uint16_t)(stoi(*r));
                options_->width = width_;
            }
        }},
        { CONTROL_KEY_HEIGHT, [this](const std::optional<std::string>& r) {
            if(r) {
                height_ = (uint16_t)(stoi(*r));
                options_->height = height_;
            }
        }},
        { CONTROL_KEY_COMPRESSION, [this](const std::optional<std::string>& r) {
            if(r) {
                compression_ = stoi(*r);
                options_->compression = compression_;
                // No camera restart: the encoder picks this up when the
                // next take starts (DngEncoder::setup_encoder).
            }
        }},
        // Testing only: "0" lets a lossy ratio run above its pixel-rate
        // limit instead of falling back to lossless, to measure the limit.
        { "lossy_fallback", [this](const std::optional<std::string>& r) {
            options_->lossy_fallback = !r || *r != "0";
            console->info("lossy fallback {}", options_->lossy_fallback ? "on" : "OFF (testing)");
        }},
        { "clean_preview", [this](const std::optional<std::string>& r) {
            if(r) {
                Preview::clean_layout = (*r == "1");
                console->info("⇢ clean HDMI {}", Preview::clean_layout ? "on" : "off");
            }
        }},
        { "lv_zoom", [this](const std::optional<std::string>& r) {
            if(r) {
                double zoomFactor = stod(*r);
                // Retrieve the maximum sensor area
                libcamera::Rectangle sensor_area = app_->GetCameras()[0]->controls().at(&controls::ScalerCrop).max().get<libcamera::Rectangle>();

                // Calculate the dimensions of the zoomed-in area based on the zoom factor
                int w = static_cast<int>(sensor_area.width / zoomFactor);
                int h = static_cast<int>(sensor_area.height / zoomFactor);

                // Calculate the top-left corner of the new crop area to keep it centered
                int x = (sensor_area.width - w) / 2;
                int y = (sensor_area.height - h) / 2;

                // Define the crop rectangle
                libcamera::Rectangle crop(x, y, w, h);

                // Translate the crop rectangle by the sensor area's top-left point to align with the global coordinate system, if necessary
                // This step might be redundant if the sensor_area's top-left is already considered (0,0) in your coordinate system.
                // crop.translateBy(sensor_area.topLeft());

                // Log and apply the crop
                LOG(2, "Using crop " << crop.toString());
                libcamera::ControlList cl;
                cl.set(controls::ScalerCrop, crop);
                app_->SetControls(cl);
            }
        }},
        { CONTROL_KEY_FRAMERATE, [this](const std::optional<std::string>& r) {
            if(r) {
                framerate_ = stof(*r);
                options_->framerate = framerate_;

                long int durationValues[2] = { static_cast<long int>(1000000.0 / framerate_),
                                            static_cast<long int>(1000000.0 / framerate_) };

                libcamera::Span<const long int, 2> durationRange(durationValues, 2);
                libcamera::ControlList cl;
                cl.set(libcamera::controls::FrameDurationLimits, durationRange);

                // keep the shutter angle constant across fps changes, otherwise the
                // previous ExposureTime gets clamped to the new frame duration
                if(shutter_angle_ > 0.0){
                    shutter_speed_ = 1.0 / ((framerate_ * 360.0) / shutter_angle_);
                    uint64_t shutterTime = shutter_speed_ * 1e+6;
                    cl.set(libcamera::controls::ExposureTime, shutterTime);
                }

                app_->SetControls(cl);
            }
        }},
        { CONTROL_KEY_CAMERAINIT, [this](const std::optional<std::string>& r) {
            cameraInit_ = true;
        }},
        { CONTROL_KEY_THUMBNAIL, [this](const std::optional<std::string>& r) {
            if(r) {
                options_->thumbnail = stoi(*r);
            }
        }},
        { CONTROL_KEY_THUMBNAIL_SIZE, [this](const std::optional<std::string>& r) {
            if(r) {
                options_->thumbnailSize = stoi(*r);
                cameraInit_ = true;
            }
        }},
        { "log_level", [this](const std::optional<std::string>& r) {
            if(r) {
                spdlog::set_level(spdlog::level::from_str(*r));
            }
        }},
        { "mic_gain", [this](const std::optional<std::string>& r) {
            if(r) {
                options_->mic_gain = stoi(*r);
                system(("amixer -c 1 sset 'Mic' " + *r + " > /dev/null 2>&1").c_str());
            }
        }},
        { CONTROL_KEY_ZOOM, [this](const std::optional<std::string> &r)
        {
            if (!r)                // empty publish → ignore
                return;

            /* ─────────── 0. parse & deduplicate ─────────── */
            static double last_z = 1.0;                         // remember previous
            double z = std::clamp(std::stod(*r), 0.10, 25.0);   // keep sane range

            console->debug("ZOOM raw='{}'  parsed={:.3f}  prev={:.3f}",
                        *r, z, last_z);

            if (std::abs(z - last_z) < 1e-3) {                  // no real change
                console->debug("… duplicate – ignored");
                return;
            }
            last_z = z;
            options_->SetZoom(z);                               // store for CLI / save

            /* ─────────── 1. active sensor area ──────────── */
            libcamera::Rectangle sensor =
                app_->GetCameras()[0]->properties()
                    .get(libcamera::properties::ScalerCropMaximum)
                    .value_or(libcamera::Rectangle());          // fallback 0,0,0,0

            uint32_t Sw = sensor.width;                         // e.g. 3856
            uint32_t Sh = sensor.height;                        // e.g. 2180
            console->debug("Sensor active {}×{}  {}", Sw, Sh, sensor.toString());

            /* ─────────── 2. requested FoV (pixels) ──────── */
            float w_frac = 1.f / z;
            float h_frac = w_frac;
            float x_frac = (1.f - w_frac) / 2.f;
            float y_frac = x_frac;

            uint32_t x = static_cast<uint32_t>(x_frac * Sw) & ~1U;   // even align
            uint32_t y = static_cast<uint32_t>(y_frac * Sh) & ~1U;
            uint32_t w = static_cast<uint32_t>(w_frac * Sw) & ~1U;
            uint32_t h = static_cast<uint32_t>(h_frac * Sh) & ~1U;

            libcamera::Rectangle crop(x, y, w, h);
            console->debug("Crop rect {}", crop.toString());

            /* ─────────── 3. per-stream rectangles ───────── */
            const auto &streams = app_->GetCameras()[0]->streams();
            std::vector<libcamera::Rectangle> rects;
            rects.reserve(streams.size());

            for (size_t i = 0; i < streams.size(); ++i)
            {
                bool crop_this = (i == 0 || i == 2) ||               // preview & lo-res
                                (i == 1 && options_->ZoomRaw());    // RAW if flag
                rects.emplace_back(crop_this ? crop : sensor);
                console->debug("· stream {}  {}", i, rects.back().toString());
            }

            /* ─────────── 4. push to ISP ─────────────────── */
            libcamera::ControlList cl(app_->GetCameras()[0]->controls());
            cl.set(controls::ScalerCrop, crop);          //  ← no “rpi::”
            cl.set(controls::rpi::StatsOutputEnable, true);
            app_->SetControls(cl);


            console->info("⇢ live zoom now {:.2f}×", z);

        }},   // end CONTROL_KEY_ZOOM

    };

    sub.on_message([this, &handlers](std::string channel, std::string msg) {
        console->trace("{} from: {}", msg, channel);

        auto r = redis_->get(msg);

        auto it = handlers.find(msg);
        if (it != handlers.end()) {
            it->second(r);
        }
        
        redis_->bgsave();
    });

    sub.subscribe(CHANNEL_CONTROLS);

    while (true) {
        try {
            if(abortThread_){
                return;
            }
            sub.consume();
        } catch (const Error &err) {
            // Handle exceptions.
        }
    }
}
