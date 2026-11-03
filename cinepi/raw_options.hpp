/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * raw_options.hpp – common run-time options for cinepi-raw
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "core/video_options.hpp"

struct RawOptions : public VideoOptions
{
    RawOptions()
        : VideoOptions()
        , keep16(false)                     // NEW → default = pack to 12-bit
    {
        using namespace boost::program_options;
        options_.add_options();
    }

    /* ─── generic / redis ─────────────────────────────────────── */
    std::optional<std::string> redis;

    /* ─── clip organisation ───────────────────────────────────── */
    uint32_t       clip_number{};
    std::string    mediaDest;
    std::string    folder;

    /* sensor-local port name (“cam0” / “cam1”) – NEW */
    std::string    camPort;                 // filled by CinePiProcess
    char           camLetter{'A'};          // first letter of take names (--cam-letter)

    /* ─── capture parameters ──────────────────────────────────── */
    bool        awbEn{};
    int         compression{};
    bool        lossy_fallback{true};   /* Redis lossy_fallback=0: lossy above its limit stays lossy (testing) */
    int         thumbnail{};
    int         thumbnailSize{};
    uint16_t    rawCrop[4]{};

    uint8_t     mic_gain{};

    float       wb{};
    std::string sensor;
    std::string model;
    std::string make;
    std::optional<std::string> ucm;
    std::string serial;

    float       clipping{};

    /* keep full 16-bit raw instead of packing – NEW */
    bool keep16;                           // set by --keep16 in CinePiOptions

    /* worker pool sizing + tuning */
    uint32_t encode_workers { 2 };
    uint32_t disk_workers   { 8 };
    std::optional<std::vector<int>> encode_affinity;
    std::optional<std::vector<int>> disk_affinity;
    std::optional<int> encode_nice;
    std::optional<int> disk_nice;

    /* most frames/s sent to the display and the preview bridge (0 = all) */
    float preview_max_fps { 0.0f };

    /* most requests queued in libcamera at once (0 = every buffer) */
    uint32_t queue_depth { 0 };

    /* SCHED_FIFO priority for libcamera's capture thread (0 = off) */
    int capture_rt_priority { 0 };
};
