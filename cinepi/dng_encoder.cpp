/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2020, Raspberry Pi (Trading) Ltd.
 *
 * Based on mjpeg_encoder.cpp, modifications by Csaba Nagy, Will Whang & Patrik Eriksson
 *
 * dng_encoder.cpp - dng video encoder.
 */

 #include <chrono>                  // encodeThread timing
 #include <iostream>                // debugging, std::cerr
 #include <libcamera/control_ids.h> // metadata.get(controls::...)
 #include <libcamera/formats.h>     // libcamera::formats::
 #include <cstring>
 #include <stdexcept>
 #include <iomanip>
 
 #include <sstream>                 
#include <algorithm>
#include <cmath>
#include <fstream>
#include <regex>
#include <utility>
#include <sched.h>
#include <sys/resource.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif
 
 #include "dng_encoder.hpp"        
 #include "utils.hpp"               
 #include "ifd_builder.hpp"
 #include "cdng_codec.hpp"
 
 #include <sys/mman.h>              
 #include <sys/types.h>
 #include <sys/stat.h>
 #include <fcntl.h>
 #include <unistd.h>

#include "core/still_options.hpp"

#include <sys/mman.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/time.h>


#ifdef __GLIBC__
    #include <malloc.h>     // declares malloc_trim
#endif

namespace fs = std::filesystem;

#define ONE_MB 1048576
#define BLOCK_SIZE 4096 

using namespace libcamera;

static char CFA_RGGB[4] = { 0, 1, 1, 2 };
static char CFA_GRBG[4] = { 1, 0, 2, 1 };
static char CFA_BGGR[4] = { 2, 1, 1, 0 };
static char CFA_GBRG[4] = { 1, 2, 0, 1 };

// TIFF photometric interpretation values
constexpr uint16_t PHOTOMETRIC_MINISBLACK = 1;
constexpr uint16_t PHOTOMETRIC_RGB        = 2;
constexpr uint16_t PHOTOMETRIC_CFA        = 32803; // DNG CFA

// TIFF compression
constexpr uint16_t COMPRESSION_NONE = 1;

// Sample format
constexpr uint16_t SAMPLEFORMAT_UINT = 1;


struct BayerFormat
{
	char const *name;
	int bits;
	char const *order;
	bool packed;
	bool compressed;
};

static const std::map<PixelFormat, BayerFormat> bayer_formats =
{
	{ formats::SRGGB10_CSI2P, { "RGGB-10", 10, CFA_RGGB, true, false } },
	{ formats::SGRBG10_CSI2P, { "GRBG-10", 10, CFA_GRBG, true, false } },
	{ formats::SBGGR10_CSI2P, { "BGGR-10", 10, CFA_BGGR, true, false } },
	{ formats::SGBRG10_CSI2P, { "GBRG-10", 10, CFA_GBRG, true, false } },

	{ formats::SRGGB10, { "RGGB-10", 10, CFA_RGGB, false, false } },
	{ formats::SGRBG10, { "GRBG-10", 10, CFA_GRBG, false, false } },
	{ formats::SBGGR10, { "BGGR-10", 10, CFA_BGGR, false, false } },
	{ formats::SGBRG10, { "GBRG-10", 10, CFA_GBRG, false, false } },

	{ formats::SRGGB12_CSI2P, { "RGGB-12", 12, CFA_RGGB, true, false } },
	{ formats::SGRBG12_CSI2P, { "GRBG-12", 12, CFA_GRBG, true, false } },
	{ formats::SBGGR12_CSI2P, { "BGGR-12", 12, CFA_BGGR, true, false } },
	{ formats::SGBRG12_CSI2P, { "GBRG-12", 12, CFA_GBRG, true, false } },

	{ formats::SRGGB12, { "RGGB-12", 12, CFA_RGGB, false, false } },
	{ formats::SGRBG12, { "GRBG-12", 12, CFA_GRBG, false, false } },
	{ formats::SBGGR12, { "BGGR-12", 12, CFA_BGGR, false, false } },
	{ formats::SGBRG12, { "GBRG-12", 12, CFA_GBRG, false, false } },

	{ formats::SRGGB16, { "RGGB-16", 16, CFA_RGGB, false, false } },
	{ formats::SGRBG16, { "GRBG-16", 16, CFA_GRBG, false, false } },
	{ formats::SBGGR16, { "BGGR-16", 16, CFA_BGGR, false, false } },
	{ formats::SGBRG16, { "GBRG-16", 16, CFA_GBRG, false, false } },

	{ formats::R10_CSI2P, { "BGGR-10", 10, CFA_BGGR, true, false } },
	{ formats::R10, { "BGGR-10", 10, CFA_BGGR, false, false } },
	// Currently not in the main libcamera branch
        { formats::R12_CSI2P, { "BGGR-12", 12, CFA_BGGR, true, false } },
	{ formats::R12, { "BGGR-12", 12, CFA_BGGR, false, false } },
    { formats::R16, { "BGGR-16", 16, CFA_BGGR, false, false } },

	/* PiSP compressed formats. */
	{ formats::RGGB_PISP_COMP1, { "RGGB-16-PISP", 16, CFA_RGGB, false, true } },
	{ formats::GRBG_PISP_COMP1, { "GRBG-16-PISP", 16, CFA_GRBG, false, true } },
	{ formats::GBRG_PISP_COMP1, { "GBRG-16-PISP", 16, CFA_GBRG, false, true } },
	{ formats::BGGR_PISP_COMP1, { "BGGR-16-PISP", 16, CFA_BGGR, false, true } },
};

// mono_formats should stay *empty* for these raw formats
static const std::map<PixelFormat,int> mono_formats = {
    /* leave genuine true-mono formats here, e.g. GREY8 if you ever use it */
};


bool mono_ = false;   // add as a private member of DngEncoder

void DngEncoder::setWallClockTimestamp(uint64_t us)
{
    wallclock_ts_us_ = us;
}

void DngEncoder::timecodeForIndex(uint64_t idx, uint8_t out[8]) const
{
    const int64_t base = timecodeBase();
    const int64_t per_day = base * 86400;
    int64_t f = tc_start_frames_ < 0 ? 0 : tc_start_frames_;
    f = (f + static_cast<int64_t>(idx)) % per_day;

    const int frame  = static_cast<int>(f % base);
    const int second = static_cast<int>((f / base) % 60);
    const int minute = static_cast<int>((f / (base * 60)) % 60);
    const int hour   = static_cast<int>(f / (base * 3600));

    auto bcd = [](int v) { return static_cast<uint8_t>(((v / 10) << 4) | (v % 10)); };
    out[0] = bcd(frame);
    out[1] = bcd(second);
    out[2] = bcd(minute);
    out[3] = bcd(hour);
    out[4] = out[5] = out[6] = out[7] = 0;
}

void pack_8bit_data(const uint16_t* src, uint8_t* dst, size_t num_pixels) {
    for (size_t i = 0; i < num_pixels; i++) {
        dst[0] = src[i];
    }
}

void pack_10bit_data(const uint16_t* src, uint8_t* dst, size_t num_pixels) {
    // 5 bytes can hold 4 10-bit pixels
    // Every iteration of the loop processes 4 pixels (40 bits)
    for (size_t i = 0; i < num_pixels; i += 4) {
        dst[0] = src[i] >> 2;                               // Highest 8 bits of pixel 1
        dst[1] = (src[i] << 6) | (src[i + 1] >> 4);         // Lowest 2 bits of pixel 1 + highest 6 bits of pixel 2
        dst[2] = (src[i + 1] << 4) | (src[i + 2] >> 6);     // Lowest 4 bits of pixel 2 + highest 4 bits of pixel 3
        dst[3] = (src[i + 2] << 2) | (src[i + 3] >> 8);     // Lowest 6 bits of pixel 3 + highest 2 bits of pixel 4
        dst[4] = src[i + 3];                                // Lowest 8 bits of pixel 4

        dst += 5; // Move to the next 5 bytes
    }
}

void pack_12bit_data(const uint16_t* src, uint8_t* dst, size_t num_pixels) {
    // 3 bytes can hold 2 12-bit pixels
    // Every iteration of the loop processes 2 pixels (24 bits)
    for (size_t i = 0; i < num_pixels; i += 2) {
        dst[0] = src[i] >> 4;                               // Highest 8 bits of pixel 1
        dst[1] = (src[i] << 4) | (src[i + 1] >> 8);         // Lowest 4 bits of pixel 1 + highest 4 bits of pixel 2
        dst[2] = src[i + 1];                                // Lowest 8 bits of pixel 2

        dst += 3; // Move to the next 3 bytes
    }
}

void pack_14bit_data(const uint16_t* src, uint8_t* dst, size_t num_pixels) {
    // Ensure that we have enough pixels (must be a multiple of 4)
    if (num_pixels % 4 != 0) return;

    // Every iteration of the loop processes 4 pixels (56 bits)
    for (size_t i = 0; i < num_pixels; i += 4) {
        dst[0] = (src[i] >> 6);                                  // Highest 8 bits of pixel 1
        dst[1] = ((src[i] & 0x3F) << 2) | (src[i + 1] >> 12);    // Lowest 6 bits of pixel 1 and highest 2 bits of pixel 2
        dst[2] = (src[i + 1] >> 4) & 0xFF;                       // Middle 8 bits of pixel 2
        dst[3] = ((src[i + 1] & 0xF) << 4) | (src[i + 2] >> 10); // Lowest 4 bits of pixel 2 and highest 4 bits of pixel 3
        dst[4] = (src[i + 2] >> 2) & 0xFF;                       // Middle 8 bits of pixel 3
        dst[5] = ((src[i + 2] & 0x3) << 6) | (src[i + 3] >> 8);  // Lowest 2 bits of pixel 3 and highest 6 bits of pixel 4
        dst[6] = src[i + 3] & 0xFF;                              // Lowest 8 bits of pixel 4

        dst += 7; // Move to the next 7 bytes
    }
}

#include <vector>   // one new header

/* ────────────────────────────────────────────────────────────── */
/*  Helper: pack a single 16-bit row → 12-bit packed               */
/*  width must be even (IMX585 gives even pixel counts).          */
/* ────────────────────────────────────────────────────────────── */
static inline void pack_row_12bit(const uint16_t *src,
                                  uint8_t       *dst,
                                  uint32_t       width)
{
    for (uint32_t x = 0; x < width; x += 2)
    {
        uint16_t p0 = src[x];
        uint16_t p1 = src[x + 1];
        dst[0] =  p0 >> 4;                     /* upper 8 bits of pixel 0      */
        dst[1] = (p0 << 4) | (p1 >> 8);        /* lower 4 + upper 4            */
        dst[2] =  p1;                          /* lower 8 bits of pixel 1       */
        dst += 3;
    }
}


/* ────────────────────────────────────────────────────────────── */
/*  Helper: pack a single 16-bit row → 10-bit packed               */
/*  DNG/TIFF BitsPerSample=10 is a continuous MSB-first bitstream: */
/*  4 pixels occupy 5 bytes.  width must be a multiple of 4.       */
/* ────────────────────────────────────────────────────────────── */
static inline void pack_row_10bit(const uint16_t *src,
                                  uint8_t       *dst,
                                  uint32_t       width)
{
    for (uint32_t x = 0; x < width; x += 4)
    {
        uint16_t p0 = src[x], p1 = src[x + 1];
        uint16_t p2 = src[x + 2], p3 = src[x + 3];
        dst[0] =  p0 >> 2;                  /* p0[9:2]                       */
        dst[1] = (p0 << 6) | (p1 >> 4);     /* p0[1:0] + p1[9:4]             */
        dst[2] = (p1 << 4) | (p2 >> 6);     /* p1[3:0] + p2[9:6]             */
        dst[3] = (p2 << 2) | (p3 >> 8);     /* p2[5:0] + p3[9:8]             */
        dst[4] =  p3;                       /* p3[7:0]                       */
        dst += 5;
    }
}

/* ────────────────────────────────────────────────────────────── */
/*  Helpers: a row of 16-bit containers (the sample in the top     */
/*  bits, as the PiSP front end delivers it) straight to packed    */
/*  12- or 10-bit, MSB first. Same bytes as shifting the row down  */
/*  and running pack_row_12bit / pack_row_10bit, at a fraction of  */
/*  the time: the uncompressed 90 fps scope modes spent ~1.6 cores */
/*  in the scalar loops.                                           */
/* ────────────────────────────────────────────────────────────── */
/* Frame buffers live in their own anonymous mappings, not the malloc heap.
 * A compressed frame hands the unused tail of its buffer back with madvise,
 * and a take that did that to heap memory died with "malloc assertion
 * failure in sysmalloc" (2026-10-27). The mapping's first page records its
 * size, so a buffer from an older take can be told apart and unmapped. */
static constexpr size_t FRAME_HDR = 4096;

static uint8_t *frameAlloc(size_t size)
{
    void *base = mmap(nullptr, size + FRAME_HDR, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (base == MAP_FAILED)
        return nullptr;
    *static_cast<size_t *>(base) = size;
    return static_cast<uint8_t *>(base) + FRAME_HDR;
}

static size_t frameSize(const uint8_t *p)
{
    return *reinterpret_cast<const size_t *>(p - FRAME_HDR);
}

static void frameFree(uint8_t *p)
{
    if (p)
        munmap(p - FRAME_HDR, frameSize(p) + FRAME_HDR);
}

static inline void pack_row_16to12(const uint16_t *src, uint8_t *dst, uint32_t width)
{
    uint32_t x = 0;
#if defined(__aarch64__)
    /* per pair a, b: a >> 8, (a & 0xF0) | b >> 12, b >> 4 */
    for (; x + 16 <= width; x += 16, dst += 24)
    {
        const uint16x8x2_t p = vld2q_u16(src + x);
        uint8x8x3_t o;
        o.val[0] = vshrn_n_u16(p.val[0], 8);
        o.val[1] = vorr_u8(vmovn_u16(vandq_u16(p.val[0], vdupq_n_u16(0xF0))), vmovn_u16(vshrq_n_u16(p.val[1], 12)));
        o.val[2] = vshrn_n_u16(p.val[1], 4);
        vst3_u8(dst, o);
    }
#endif
    for (; x < width; x += 2, dst += 3)
    {
        const uint16_t p0 = src[x] >> 4, p1 = src[x + 1] >> 4;
        dst[0] =  p0 >> 4;
        dst[1] = (p0 << 4) | (p1 >> 8);
        dst[2] =  p1;
    }
}

#if defined(__aarch64__)
/* where packed byte j of 8 groups comes from, when byte k of every group is
 * one 8-lane vector: lane j / 5 of vector j % 5 */
struct Pack10Order
{
    uint8_t v[48];
    constexpr Pack10Order() : v{}
    {
        for (int j = 0; j < 40; j++)
            v[j] = static_cast<uint8_t>((j % 5) * 8 + j / 5);
    }
};
static constexpr Pack10Order kPack10Order{};
#endif

/* width must be a multiple of 4 */
static inline void pack_row_16to10(const uint16_t *src, uint8_t *dst, uint32_t width)
{
    uint32_t x = 0;
#if defined(__aarch64__)
    /* each 4-px group's five bytes, a lane per group, then interleaved */
    for (; x + 32 <= width; x += 32, dst += 40)
    {
        const uint16x8x4_t p = vld4q_u16(src + x);
        const uint8x8_t b0 = vshrn_n_u16(p.val[0], 8);
        const uint8x8_t b1 = vorr_u8(vmovn_u16(vandq_u16(p.val[0], vdupq_n_u16(0xC0))),
                                     vmovn_u16(vshrq_n_u16(p.val[1], 10)));
        const uint8x8_t b2 = vorr_u8(vmovn_u16(vandq_u16(vshrq_n_u16(p.val[1], 2), vdupq_n_u16(0xF0))),
                                     vmovn_u16(vshrq_n_u16(p.val[2], 12)));
        const uint8x8_t b3 = vorr_u8(vmovn_u16(vandq_u16(vshrq_n_u16(p.val[2], 4), vdupq_n_u16(0xFC))),
                                     vmovn_u16(vshrq_n_u16(p.val[3], 14)));
        const uint8x8_t b4 = vshrn_n_u16(p.val[3], 6);
        const uint8x16x3_t t = { { vcombine_u8(b0, b1), vcombine_u8(b2, b3), vcombine_u8(b4, b4) } };
        vst1q_u8(dst, vqtbl3q_u8(t, vld1q_u8(kPack10Order.v)));
        vst1q_u8(dst + 16, vqtbl3q_u8(t, vld1q_u8(kPack10Order.v + 16)));
        vst1_u8(dst + 32, vqtbl3_u8(t, vld1_u8(kPack10Order.v + 32)));
    }
#endif
    for (; x < width; x += 4, dst += 5)
    {
        const uint16_t p0 = src[x] >> 6, p1 = src[x + 1] >> 6;
        const uint16_t p2 = src[x + 2] >> 6, p3 = src[x + 3] >> 6;
        dst[0] =  p0 >> 2;
        dst[1] = (p0 << 6) | (p1 >> 4);
        dst[2] = (p1 << 4) | (p2 >> 6);
        dst[3] = (p2 << 2) | (p3 >> 8);
        dst[4] =  p3;
    }
}

/* ────────────────────────────────────────────────────────────── */
/*  Helper: MIPI CSI-2 RAW10 row → DNG 10-bit packed row.          */
/*  CSI-2 groups 4 px in 5 bytes as four MSB bytes followed by a   */
/*  single byte holding the four 2-bit LSB fields, p0 in bits[1:0].*/
/*  That is NOT the DNG bit order, so it has to be repacked.       */
/* ────────────────────────────────────────────────────────────── */
static inline void unpack_row_csi2p10(const uint8_t *src,
                                      uint16_t      *dst,
                                      uint32_t       width)
{
    for (uint32_t x = 0; x < width; x += 4)
    {
        const uint8_t lsb = src[4];
        dst[x + 0] = (uint16_t)(src[0] << 2) | ( lsb       & 0x3);
        dst[x + 1] = (uint16_t)(src[1] << 2) | ((lsb >> 2) & 0x3);
        dst[x + 2] = (uint16_t)(src[2] << 2) | ((lsb >> 4) & 0x3);
        dst[x + 3] = (uint16_t)(src[3] << 2) | ((lsb >> 6) & 0x3);
        src += 5;
    }
}


struct Matrix
{
Matrix(float m0, float m1, float m2,
       float m3, float m4, float m5,
       float m6, float m7, float m8)
    {
        m[0] = m0, m[1] = m1, m[2] = m2;
        m[3] = m3, m[4] = m4, m[5] = m5;
        m[6] = m6, m[7] = m7, m[8] = m8;
    }
    Matrix(float diag0, float diag1, float diag2) : Matrix(diag0, 0, 0, 0, diag1, 0, 0, 0, diag2) {}
    Matrix() {}
    float m[9];
    Matrix T() const
    {
        return Matrix(m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]);
    }
    Matrix C() const
    {
        return Matrix(m[4] * m[8] - m[5] * m[7], -(m[3] * m[8] - m[5] * m[6]), m[3] * m[7] - m[4] * m[6],
                      -(m[1] * m[8] - m[2] * m[7]), m[0] * m[8] - m[2] * m[6], -(m[0] * m[7] - m[1] * m[6]),
                      m[1] * m[5] - m[2] * m[4], -(m[0] * m[5] - m[2] * m[3]), m[0] * m[4] - m[1] * m[3]);
    }
    Matrix Adj() const { return C().T(); }
    float Det() const
    {
        return (m[0] * (m[4] * m[8] - m[5] * m[7]) -
                m[1] * (m[3] * m[8] - m[5] * m[6]) +
                m[2] * (m[3] * m[7] - m[4] * m[6]));
    }
    Matrix Inv() const { return Adj() * (1.0 / Det()); }
    Matrix operator*(Matrix const &other) const
    {
        Matrix result;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                result.m[i * 3 + j] =
                    m[i * 3] * other.m[j] + m[i * 3 + 1] * other.m[3 + j] + m[i * 3 + 2] * other.m[6 + j];
        return result;
    }
    Matrix operator*(float const &f) const
    {
        Matrix result;
        for (int i = 0; i < 9; i++)
            result.m[i] = m[i] * f;
        return result;
    }
};

#include <pthread.h>
#include <cerrno>

DngEncoder::DngEncoder(RawOptions const *options)
    : Encoder(options), // Assuming you're calling the base class constructor
      write12bit_(false),
      encoder_initialized_(false),
      encodeCheck_(false),
      resetCount_(false),
      index_(0),
      frames_(0),
      options_(options)
{
    console = spdlog::get("dng_encoder");
    if (!console)
        console = spdlog::stdout_color_mt("dng_encoder");

    if (options_)
    {
        encode_worker_count_ = std::max<uint32_t>(1, options_->encode_workers);
        disk_worker_count_   = std::max<uint32_t>(1, options_->disk_workers);
        encode_affinity_     = options_->encode_affinity;
        disk_affinity_       = options_->disk_affinity;
        encode_nice_         = options_->encode_nice;
        disk_nice_           = options_->disk_nice;
    }
    else
    {
        encode_worker_count_ = 2;
        disk_worker_count_   = 8;
    }

    encode_threads_.reserve(encode_worker_count_);
    for (size_t i = 0; i < encode_worker_count_; ++i)
        encode_threads_.emplace_back(&DngEncoder::encodeThread, this, static_cast<int>(i));

    disk_threads_.reserve(disk_worker_count_);
    for (size_t i = 0; i < disk_worker_count_; ++i)
        disk_threads_.emplace_back(&DngEncoder::diskThread, this, static_cast<int>(i));
    sync_thread_ = std::thread(&DngEncoder::syncThread, this);

    console->info("DngEncoder started with {} encode worker(s) and {} disk worker(s)",
                  encode_worker_count_,
                  disk_worker_count_);
}

DngEncoder::~DngEncoder()
{
    stop_warm_.store(true);
    if (warm_thread_.joinable())
        warm_thread_.join();
    stopThreads();
    drainPooledBuffers();
    console->info("DngEncoder stopped!");
}

void DngEncoder::stopThreads()
{
    // Encoders first: they drain their queue into the disk queue, so the
    // disk writers must keep running until the last encoded frame is in.
    // Stopping both at once let a writer exit on an empty disk queue while
    // an encoder was still finishing a frame, which was then never written.
    if (!stop_encode_.exchange(true, std::memory_order_acq_rel))
        encode_cond_var_.notify_all();

    for (auto &thread : encode_threads_)
    {
        if (thread.joinable())
            thread.join();
    }

    {
        // Set under the lock so a writer can't miss the wake-up between
        // checking its predicate and going to sleep.
        std::lock_guard<std::mutex> lock(disk_mutex_);
        stop_disk_.store(true, std::memory_order_release);
    }
    disk_cond_var_.notify_all();

    for (auto &thread : disk_threads_)
    {
        if (thread.joinable())
            thread.join();
    }

    {
        std::lock_guard<std::mutex> lk(sync_mtx_);
        stop_sync_ = true;
    }
    sync_cv_.notify_all();
    if (sync_thread_.joinable())
        sync_thread_.join();

    encode_threads_.clear();
    disk_threads_.clear();
}

void DngEncoder::configureThreadContext(const std::string &baseName,
                                        size_t index,
                                        size_t total,
                                        const std::optional<std::vector<int>> &affinity,
                                        const std::optional<int> &nice_value)
{
    std::string name = baseName + std::to_string(index);
    if (name.size() >= 16)
        name.resize(15);

    if (pthread_setname_np(pthread_self(), name.c_str()) != 0)
    {
        if (console)
            console->warn("{}: failed to set thread name: {}", name, strerror(errno));
    }

    std::vector<int> cpus_to_pin;
    if (affinity && !affinity->empty())
    {
        if (affinity->size() >= total)
        {
            cpus_to_pin.push_back((*affinity)[index % affinity->size()]);
        }
        else
        {
            cpus_to_pin.assign(affinity->begin(), affinity->end());
        }

        cpu_set_t cpu_mask;
        CPU_ZERO(&cpu_mask);
        for (int cpu : cpus_to_pin)
            CPU_SET(cpu, &cpu_mask);

        if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_mask), &cpu_mask) != 0)
        {
            if (console)
                console->warn("{}: failed to set CPU affinity: {}", name, strerror(errno));
        }
        else
        {
            std::ostringstream oss;
            for (size_t i = 0; i < cpus_to_pin.size(); ++i)
            {
                if (i)
                    oss << ',';
                oss << cpus_to_pin[i];
            }
            if (console)
                console->debug("{} pinned to CPU(s) {}", name, oss.str());
        }
    }

    if (nice_value)
    {
        if (setpriority(PRIO_PROCESS, 0, *nice_value) != 0)
        {
            if (console)
                console->warn("{}: failed to set nice level {}: {}", name, *nice_value, strerror(errno));
        }
        else if (console)
        {
            console->debug("{} nice level set to {}", name, *nice_value);
        }
    }
}

void DngEncoder::EncodeBuffer(int fd, size_t size, void *mem, StreamInfo const &info, int64_t timestamp_us)
{
    {
        std::lock_guard<std::mutex> lock(encode_mutex_);
    }
    {
        input_done_callback_(nullptr);
        output_ready_callback_(mem, size, timestamp_us, true);
    }       
}

void DngEncoder::EncodeBuffer2(int fd, size_t size, void *mem, StreamInfo const &info, size_t losize, void *lomem, StreamInfo const &loinfo, int64_t timestamp_us, CompletedRequest::ControlList const &metadata)
{
    {
        if (stop_encode_.load(std::memory_order_acquire))
            return;

        // Snapshot the thumbnail (full lores YUV420 frame) NOW, while the
        // buffer is still guaranteed clean. The event loop blends preview
        // overlays into the live lores buffer right after this call, and the
        // encode workers run asynchronously — reading the live buffer from
        // them would bake overlays into the DNG thumbnails.
        // The snapshot is stored stride-free: Y (w*h), U (w/2*h/2), V (w/2*h/2)
        // so dng_save can build a colour RGB thumbnail. If the source buffer
        // is too small for full YUV420 we fall back to a Y-only (mono) copy.
        auto thumb = std::make_shared<std::vector<uint8_t>>();
        if (lomem && loinfo.width && loinfo.height)
        {
            const uint8_t *src = static_cast<const uint8_t *>(lomem);
            const size_t y_size    = (size_t)loinfo.width * loinfo.height;
            const size_t uv_width  = loinfo.width / 2;
            const size_t uv_height = loinfo.height / 2;
            const size_t uv_stride = loinfo.stride / 2;
            const size_t src_yuv_size = (size_t)loinfo.stride * loinfo.height +
                                        2 * uv_stride * uv_height;

            if (losize >= src_yuv_size && uv_width && uv_height)
            {
                thumb->resize(y_size + 2 * uv_width * uv_height);
                uint8_t *dst = thumb->data();
                for (unsigned int y = 0; y < loinfo.height; y++)
                    memcpy(dst + (size_t)y * loinfo.width,
                           src + (size_t)y * loinfo.stride, loinfo.width);

                const uint8_t *srcU = src + (size_t)loinfo.stride * loinfo.height;
                const uint8_t *srcV = srcU + uv_stride * uv_height;
                uint8_t *dstU = dst + y_size;
                uint8_t *dstV = dstU + uv_width * uv_height;
                for (size_t y = 0; y < uv_height; y++)
                {
                    memcpy(dstU + y * uv_width, srcU + y * uv_stride, uv_width);
                    memcpy(dstV + y * uv_width, srcV + y * uv_stride, uv_width);
                }
            }
            else
            {
                thumb->resize(y_size);
                for (unsigned int y = 0; y < loinfo.height; y++)
                    memcpy(thumb->data() + (size_t)y * loinfo.width,
                           src + (size_t)y * loinfo.stride, loinfo.width);
            }
        }

        std::lock_guard<std::mutex> lock(encode_mutex_);

        if (index_ == 0)
        {
            // The first frame of a take fixes the timecode for the whole
            // take; every later frame is this plus its index. This runs on
            // the event loop right after the controller has set the wall
            // clock for this same frame, which the encode workers can't
            // rely on (by the time they run it belongs to a later frame).
            uint64_t ts_us = wallclock_ts_us_ ? wallclock_ts_us_ : static_cast<uint64_t>(timestamp_us);
            time_t secs = static_cast<time_t>(ts_us / 1'000'000);
            struct tm lt;
            localtime_r(&secs, &lt);
            const int64_t base = timecodeBase();
            const int64_t sec_of_day = lt.tm_hour * 3600 + lt.tm_min * 60 + lt.tm_sec;
            tc_start_frames_ = sec_of_day * base
                             + static_cast<int64_t>((ts_us % 1'000'000) * base / 1'000'000);

            uint8_t tc[8];
            timecodeForIndex(0, tc);
            std::copy(std::begin(tc), std::end(tc), originationTimeCode.begin());
            originationDate[0] = static_cast<uint16_t>(lt.tm_year + 1900);
            originationDate[1] = static_cast<uint16_t>(lt.tm_mon + 1);
            originationDate[2] = static_cast<uint16_t>(lt.tm_mday);
        }

        EncodeItem item = { mem, size, info, lomem, losize, loinfo, thumb, metadata, timestamp_us, index_++,
                            lost_frames_.load(std::memory_order_relaxed) };
        encode_queue_.push(item);
        encode_cond_var_.notify_one();
    }
}

/* ────────────────────────────────────────────────────────────── */
/*  Helper – encode float → TIFF RATIONAL                         */
/* ────────────────────────────────────────────────────────────── */
static inline void encode_rational_array(const float *src,
                                         int          count,
                                         int32_t     *dst,
                                         int32_t      scale = 10000)
{
    for (int i = 0; i < count; ++i)
    {
        float v = src[i];
        if (!std::isfinite(v) || scale == 0)
        {
            dst[2*i]   = 0;
            dst[2*i+1] = 1;
        }
        else
        {
            dst[2*i]   = static_cast<int32_t>(std::round(v * scale));
            dst[2*i+1] = scale;
        }
    }
}

/* ────────────────────────────────────────────────────────────── */
/*  Helper – power-of-two align                                   */
/* ────────────────────────────────────────────────────────────── */
static inline uint32_t align_up(uint32_t v, uint32_t a)
{
    return (v + a - 1) & ~(a - 1);
}

/* ────────────────────────────────────────────────────────────── */
/*  Public: setup_encoder                                         */
/* ────────────────────────────────────────────────────────────── */
void DngEncoder::setup_encoder(const libcamera::StreamConfiguration &cfg,
                               const libcamera::StreamConfiguration &lo_cfg,
                               const CompletedRequest::ControlList  &metadata)
{
    /* ──  Pixel format – Bayer only  ──────────────────────────── */
    auto it = bayer_formats.find(cfg.pixelFormat);
    if (it == bayer_formats.end())
        throw std::runtime_error("Unsupported Bayer format " + cfg.pixelFormat.toString());

    const BayerFormat &bf          = it->second;
    dng_info.bits                  = bf.bits;
    dng_info.white                 = (1u << bf.bits) - 1u;
    dng_info.photometric           = PHOTOMETRIC_CFA;
    dng_info.samples_per_pixel     = 1;
    std::memcpy(dng_info.bayer_order, bf.order, 4);
    dng_info.black_level_repeat_dim[0] = 2;
    dng_info.black_level_repeat_dim[1] = 2;

    /*
     * By default we pack 16-bit containers down to 12-bit unless the user asked
     * for --keep16. A genuine 16-bit ClearHDR mode is the exception: its samples
     * span the whole container, so down-packing would discard exactly the extra
     * dynamic range the mode exists to capture. mode.bit_depth is 0 when --mode
     * was not supplied, so fall back to the HDR flag in that case.
     */
    const bool sensor_16bit = options_->mode.bit_depth == 16 ||
                             (options_->mode.bit_depth == 0 && options_->hdr == "sensor");
    write12bit_ = (bf.bits == 16) && !options_->keep16 && !sensor_16bit;

    /*
     * When the sensor is running a 10-bit mode the PiSP frontend still hands
     * us a 16-bit container with the sample left-aligned, so packing to 12
     * bits stores two guaranteed-zero LSBs per pixel. Emit a true 10-bit DNG
     * instead: identical image data at 1.25 B/px instead of 1.5 B/px, which
     * is what lets 4K sustain the higher frame rates the mode allows.
     */
    /*
     * The imx585 12-bit ClearHDR mode is CCMP: the sensor packs its wide
     * combined signal into 12 bits through a piecewise-linear gradation
     * compression curve, so the stored code is NOT proportional to light.
     * Everything downstream assumes linear, so white balance lands on
     * companded values and the picture comes out heavily magenta. The DNG
     * answer is a LinearizationTable, written below.
     */
    ccmp_linearize_ = write12bit_ && options_->hdr == "sensor" &&
                      options_->mode.bit_depth == 12 &&
                      options_->sensor_model == "imx585" &&
                      options_->ccmp_knee[0] > 0 && options_->ccmp_knee[1] > options_->ccmp_knee[0];

    write10bit_ = write12bit_ && options_->mode.bit_depth == 10;
    if (write10bit_) {
        write12bit_ = false;
        dng_info.bits  = 10;
        dng_info.white = (1u << 10) - 1u;
    }
    else if (write12bit_) {
        dng_info.bits  = 12;
        dng_info.white = (1u << 12) - 1u;

        /* rescale black levels already in the array */
        for (float &bl : dng_info.black_levels)
            bl = bl * dng_info.white / 65535.f;
    }
    else {
        dng_info.white = (1u << dng_info.bits) - 1u;   // 65 535 for true 16-bit
    }


    for (float &bl : dng_info.black_levels)          // already filled earlier
    bl = bl * dng_info.white / 65535.f;          // 16-bit → 12-bit scale


    /* ──  Black-level defaults (16-bit = 256 DN)  ─────────────── */
    std::fill(std::begin(dng_info.black_levels),
              std::end(dng_info.black_levels),
              256.f);

    if (auto bl = metadata.get(controls::SensorBlackLevels); bl && bl->size() >= 4)
        std::copy(bl->begin(), bl->end(), dng_info.black_levels);

    /* ──  White-balance gains & CCM  ──────────────────────────── */
    std::fill(std::begin(dng_info.NEUTRAL), std::end(dng_info.NEUTRAL), 1.f);
    Matrix wb(1, 1, 1);

    if (auto cg = metadata.get(controls::ColourGains); cg)
    {
        dng_info.NEUTRAL[0] = 1.f / (*cg)[0];
        dng_info.NEUTRAL[2] = 1.f / (*cg)[1];
        wb = Matrix((*cg)[0], 1, (*cg)[1]);
    }

    Matrix ccm(1.90255, -0.77478, -0.12777,
               -0.31338,  1.88197, -0.56858,
               -0.06001, -0.61785,  1.67786);

    if (auto m = metadata.get(controls::ColourCorrectionMatrix); m)
        ccm = Matrix((*m)[0], (*m)[1], (*m)[2],
                     (*m)[3], (*m)[4], (*m)[5],
                     (*m)[6], (*m)[7], (*m)[8]);

    Matrix rgb2xyz(0.4124564, 0.3575761, 0.1804375,
                   0.2126729, 0.7151522, 0.0721750,
                   0.0193339, 0.1191920, 0.9503041);

    Matrix cam_xyz = (rgb2xyz * ccm * wb).Inv();
    std::copy(std::begin(cam_xyz.m), std::end(cam_xyz.m), dng_info.CAM_XYZ);

    /* ──  Thumbnail (colour RGB, 8-bit; falls back to mono)  ──── */
    dng_info.thumbWidth           = lo_cfg.size.width;
    dng_info.thumbHeight          = lo_cfg.size.height;
    dng_info.thumbSamplesPerPixel = 3;
    dng_info.thumbBitsPerSample   = 8;
    dng_info.thumbPhotometric     = PHOTOMETRIC_RGB;          /* = 2 */

    /* ──  Buffer sizing  ──────────────────────────────────────── */
    const uint32_t frame  = (cfg.size.width * cfg.size.height * dng_info.bits) / 8;
    const uint32_t thumb  = 3u * lo_cfg.size.width * lo_cfg.size.height;
    dng_info.buffer_size  = align_up(frame + thumb + 64 * 1024, ONE_MB);

    /* ──  Static strings & misc  ──────────────────────────────── */
    dng_info.make       = options_->make.empty() ? "Raspberry Pi" : options_->make;
    dng_info.model      = options_->model.empty() ? "CinePi Camera" : options_->model;
    dng_info.software   = "Libcamera;cinepi-raw";
    dng_info.ucm        = options_->ucm.value_or(options_->make.empty() || options_->model.empty()
                                             ? std::string("CinePi")
                                             : options_->make + " " + options_->model);
    dng_info.serial     = options_->serial.empty() ? getHwId() : options_->serial;
    dng_info.compression = COMPRESSION_NONE;   /* thumbnail; the raw image may be tiled */

    /* ──  Compressed CinemaDNG for this take  ─────────────────── */
    /* The tile codecs read unpacked, MSB-justified 16-bit containers. The
     * lossy rungs code a 12-bit curve, so they need a <= 12-bit source; a
     * 16-bit mode asked for lossy is stored lossless instead. */
    {
        const int want = options_->compression;
        int mode = (want == 1 || want == 3 || want == 5 || want == 7) ? want : 0;
        if (mode && (bf.bits != 16 || mono_))
            mode = 0;
        if (mode > 1 && !(write12bit_ || write10bit_))
            mode = 1;
        /* above cdng::lossyMaxMpx() lossy can't keep up and loses frames,
         * so the take is recorded lossless instead */
        const double mpxPerSec = static_cast<double>(cfg.size.width) * cfg.size.height *
                                 nominal_fps_num_ / std::max<int32_t>(1, nominal_fps_den_) / 1e6;
        const double lossyMax = cdng::lossyMaxMpx(mode);
        bool tooFast = false;
        if (mode > 1 && mpxPerSec > lossyMax && options_->lossy_fallback)
        {
            tooFast = true;
            mode = 1;
        }
        if (mode != take_compression_ || mode > 1)
        {
            std::lock_guard<std::mutex> lk(rc_mtx_);
            rc_scale_ = 0.0;      /* reseed from rc_memory_ on the first frame */
        }
        take_compression_ = mode;
        /* a compressed frame is small enough that a full-size uncompressed
         * thumbnail (1.2 MB at 836x470) would be a large share of it */
        thumb_step_ = mode ? 2 : 1;
        dng_info.thumbWidth  = static_cast<uint16_t>(lo_cfg.size.width / thumb_step_);
        dng_info.thumbHeight = static_cast<uint16_t>(lo_cfg.size.height / thumb_step_);
        {
            std::lock_guard<std::mutex> lk(tables_mtx_);
            tables_.reset();              /* a take builds its own tables */
            tables_building_ = false;
        }
        if (tooFast)
            console->info("Compression: lossy {}:1 can't keep up at {:.0f} Mpx/s (limit {:.0f}): "
                          "lossless CinemaDNG instead", want, mpxPerSec, lossyMax);
        else if (mode == 1)
            console->info("Compression: lossless CinemaDNG ({}-bit LJ92 tiles)", dng_info.bits);
        else if (mode)
            console->info("Compression: lossy CinemaDNG {}:1 (12-bit DCT tiles)", mode);
        else if (want)
            console->warn("Compression {} not available for this mode; recording uncompressed", want);
    }

    /* ────────────────────────────────────────────────────────── */
    /*  Dynamic RAM limit: 90 % of current MemAvailable          */
    /* ────────────────────────────────────────────────────────── */
    std::ifstream meminfo("/proc/meminfo");
    std::string   line;
    size_t memAvail = 0, memTotal = 0;
    while (std::getline(meminfo, line))
    {
        size_t *dst = line.rfind("MemAvailable:", 0) == 0 ? &memAvail
                    : line.rfind("MemTotal:", 0) == 0     ? &memTotal : nullptr;
        if (!dst)
            continue;
        std::istringstream iss(line);
        std::string key, kB;
        iss >> key >> *dst >> kB;
        *dst *= 1024;                  /* kB → bytes */
    }

    /* Our own frame buffers, idle in the pool or still queued for the disk,
     * aren't in MemAvailable but are ours to reuse (or are freed when the
     * frame size changes), so they count. Without this every reconfigure
     * after a long take shrank the pool: 660 frames at start, then 260. */
    {
        std::lock_guard<std::mutex> lock(buffer_pool_mutex_);
        memAvail += buffer_pool_.size() * pooled_buffer_size_ + ram_bytes_.load();
    }

    constexpr double RAM_FRACTION = 0.90;   /* use 90 % of what’s free *now*  */
    /* Pooled buffers of a compressed take hold only part of their pages, so
     * adding them at full size can overshoot the machine (13.4 GB on 8):
     * never plan on more than all RAM bar 1.5 GB for everything else. */
    constexpr size_t SYSTEM_RESERVE = size_t(1536) << 20;
    size_t budget = static_cast<size_t>(RAM_FRACTION * memAvail);
    if (memTotal > SYSTEM_RESERVE)
        budget = std::min(budget, memTotal - SYSTEM_RESERVE);
    max_ram_bytes_ = std::max<size_t>(dng_info.buffer_size, budget);   /* never less than a frame */
    max_ram_buffers_ = max_ram_bytes_ / dng_info.buffer_size;

    console->info("RAM pool: up to {} frames  (~{} MB)",
                  max_ram_buffers_, (max_ram_buffers_ * dng_info.buffer_size) >> 20);
    /* Only uncompressed takes outrun the disk at speed and get a warmed
     * pool; a compressed take lost frames at its start to the zeroing. */
    warmPool(take_compression_ ? 0
                               : std::min<size_t>(max_ram_buffers_ / 2,
                                                  std::max<int32_t>(24, (nominal_fps_num_ + nominal_fps_den_ - 1) / nominal_fps_den_)));


    encoder_initialized_ = true;
    console->info("Encoder configured – {}×{} {}-bit, buffer {} MB",
                  cfg.size.width, cfg.size.height,
                  dng_info.bits, dng_info.buffer_size / ONE_MB);
}

/* ────────────────────────────────────────────────────────────── */
/*  Private: dng_save – build TIFF in-memory                      */
/* ────────────────────────────────────────────────────────────── */
size_t DngEncoder::dng_save([[maybe_unused]] int                /*thread_num*/,
                            const uint8_t                      *mem_buf,
                            const uint8_t                      *raw,
                            const StreamInfo                   &info,
                            const uint8_t                      *lomem,
                            const StreamInfo                   &loinfo,
                            size_t                              losize,
                            const libcamera::ControlList       &metadata,
                            int64_t                             timestamp_us,
                            uint64_t                            fn,
                            uint64_t                            lost)
{
    /* ──  Memory writer / TIFF header  ────────────────────────── */
    MemoryBuffer buf{const_cast<uint8_t*>(mem_buf), 0, 0,
                     static_cast<uint32_t>(dng_info.buffer_size)};
    write_pod (buf, "II", 2);           /* little-endian */
    write_uint16(buf, 42);              /* TIFF magic    */
    write_uint32(buf, 0);               /* IFD-0 offset (patched later) */

    /* ──  1.  Thumbnail copy (RGB colour, mono fallback)  ─────── */
    /* lomem is the contiguous EncodeItem::thumb snapshot of the lores frame
       (width == stride). When it holds a full YUV420 frame (losize >=
       w*h*3/2) we convert it to RGB888; a Y-only snapshot is written as
       8-bit mono instead. Compressed takes keep every thumb_step_-th pixel. */
    const uint32_t thumbW     = dng_info.thumbWidth;
    const uint32_t thumbH     = dng_info.thumbHeight;
    const uint32_t step       = thumb_step_;
    const uint32_t srcW       = loinfo.width;
    const size_t   srcYSize   = (size_t)srcW * loinfo.height;
    const bool colorThumb = lomem && losize >= srcYSize * 3 / 2;

    const uint32_t thumbOff  = buf.offset;
    uint16_t       thumbSpp  = colorThumb ? 3 : 1;
    uint16_t       thumbPhot = colorThumb ? PHOTOMETRIC_RGB : PHOTOMETRIC_MINISBLACK;

    if (colorThumb)
    {
        /* BT.601 video-range YUV420 → RGB888, one row at a time */
        const uint8_t *yPlane = lomem;
        const uint8_t *uPlane = lomem + srcYSize;
        const uint8_t *vPlane = uPlane + srcYSize / 4;
        std::vector<uint8_t> rgbRow((size_t)thumbW * 3);

        for (uint32_t y = 0; y < thumbH; ++y)
        {
            const uint32_t sy = y * step;
            const uint8_t *yRow = yPlane + (size_t)sy * srcW;
            const uint8_t *uRow = uPlane + (size_t)(sy / 2) * (srcW / 2);
            const uint8_t *vRow = vPlane + (size_t)(sy / 2) * (srcW / 2);
            for (uint32_t x = 0; x < thumbW; ++x)
            {
                const uint32_t sx = x * step;
                const int c = 298 * (yRow[sx] - 16);
                const int d = uRow[sx / 2] - 128;
                const int e = vRow[sx / 2] - 128;
                rgbRow[3 * x + 0] = std::clamp((c + 409 * e + 128) >> 8, 0, 255);
                rgbRow[3 * x + 1] = std::clamp((c - 100 * d - 208 * e + 128) >> 8, 0, 255);
                rgbRow[3 * x + 2] = std::clamp((c + 516 * d + 128) >> 8, 0, 255);
            }
            write_pod(buf, rgbRow.data(), rgbRow.size());
        }
    }
    else
    {
        std::vector<uint8_t> monoRow(thumbW);
        for (uint32_t y = 0; y < thumbH; ++y)
        {
            for (uint32_t x = 0; x < thumbW; ++x)
                monoRow[x] = lomem[(size_t)y * step * srcW + x * step];
            write_pod(buf, monoRow.data(), thumbW);
        }
    }
    const uint32_t thumbSize = buf.offset - thumbOff;

    /* ──  2a.  Per-channel black level (stored-sample scale)  ─── */
    uint16_t black[4] {};
    auto ord = bayer_formats.find(info.pixel_format)->second.order;
    if (auto bl = metadata.get(controls::SensorBlackLevels); bl && bl->size() >= 4)
    {
        for (int i = 0; i < 4; ++i)
        {
            /* map Bayer order→R,G1,G2,B */
            int c = ord[i] == 0 ? 0 :
                    ord[i] == 2 ? 3 :
                    1 + (i & 1);
            black[c] = static_cast<uint16_t>((*bl)[i] *
                                             dng_info.white / 65535.f + 0.5f);
        }
    }
    else
        std::fill(std::begin(black), std::end(black), 256);

    /* ──  2b.  ClearHDR CCMP linearisation (see the IFD below)  ── */
    std::vector<uint16_t> linTable;
    if (ccmp_linearize_)
    {
        /* the knees cinepi-raw actually programmed into the sensor */
        const double Knee1 = options_->ccmp_knee[0];
        const double Knee2 = options_->ccmp_knee[1];
        constexpr double Slope1 = 64.0, Slope2 = 16.0;     /* expansion factors      */
        const double codeKnee2 = Knee1 + (Knee2 - Knee1) / Slope1;   /* 671.875 */
        /*
         * Use the 12-bit per-channel black computed above, not
         * dng_info.black_levels[], which is still in the 16-bit container
         * domain at this point. The table is shared by all four CFA
         * channels, and the sensor companded against a single internal
         * black, so one value is the right thing to key off.
         */
        const double blk = black[0];

        linTable.resize(1u << dng_info.bits);
        for (size_t c = 0; c < linTable.size(); ++c)
        {
            const double v = static_cast<double>(c) - blk;
            double lin;
            if (v < Knee1)            lin = v;
            else if (v < codeKnee2)   lin = Knee1 + (v - Knee1) * Slope1;
            else                      lin = Knee2 + (v - codeKnee2) * Slope2;

            linTable[c] = static_cast<uint16_t>(std::clamp(blk + lin, 0.0, 65535.0));
        }
    }

    /* 2c. Raw image ---------------------------------------------- */
    const uint32_t rawOff = buf.offset;

    /*
     * Compressed CinemaDNG: one JPEG stream per tile, written straight into
     * the frame buffer. Space for the IFDs (the lossy LinearizationTable is
     * 8 KB) is kept back; a frame that would not fit, which only pathological
     * content could cause, falls back to the uncompressed path below.
     */
    constexpr uint32_t kIfdReserve = 256 * 1024;
    cdng::Tiles tiles;
    bool tiled = false;
    bool lossy = false;
    uint16_t storedBits = dng_info.bits;
    thread_local cdng::LogCurve curve;

    if (take_compression_ && buf.totalSize > rawOff + kIfdReserve)
    {
        const cdng::Source src{ raw, info.stride, info.width, info.height };
        uint8_t *out = buf.buffer + rawOff;
        uint8_t *outEnd = buf.buffer + buf.totalSize - kIfdReserve;

        /* Carried Huffman tables: rebuild at the start of a take, every 48
         * frames so they follow the scene, and (lossy) when the quantiser
         * has moved far from the scale they were built at. Only one worker
         * rebuilds; a worker that finds no tables yet uses its own. */
        auto takeTables = [&](int scale, cdng::HuffTablesPtr &use) -> bool
        {
            std::lock_guard<std::mutex> lk(tables_mtx_);
            const bool stale = !tables_ || fn >= tables_frame_ + 48 ||
                               (scale && (scale * 10 > tables_scale_ * 14 || scale * 14 < tables_scale_ * 10));
            if (stale && !tables_building_)
            {
                tables_building_ = true;
                return true;
            }
            use = tables_;
            return false;
        };
        auto publishTables = [&](bool ok, int scale, cdng::HuffTablesPtr fresh)
        {
            std::lock_guard<std::mutex> lk(tables_mtx_);
            if (ok && fresh)
            {
                tables_ = std::move(fresh);
                tables_scale_ = scale;
                tables_frame_ = fn;
            }
            tables_building_ = false;
        };

        if (take_compression_ == 1)
        {
            cdng::HuffTablesPtr use, fresh;
            const bool build = takeTables(0, use);
            tiled = cdng::encodeLossless(src, dng_info.bits, out, outEnd, tiles, use.get(),
                                         build ? &fresh : nullptr);
            if (build)
                publishTables(tiled, 0, std::move(fresh));
        }
        else
        {
            const int iso = static_cast<int>(std::lround(
                metadata.get(controls::AnalogueGain).value_or(1.f) * 100.f));
            const double K = cdng::gpLogK(iso, ccmp_linearize_);
            /* the curve reads u16 >> 4: black on the 12-bit scale */
            const double toCode12 = 4096.0 / (dng_info.white + 1.0);
            const double blk12 = (black[0] + black[1] + black[2] + black[3]) / 4.0 * toCode12;
            if (ccmp_linearize_)
                cdng::buildLogCurve(curve, K, linTable.data(), black[0], linTable.back());
            else
                cdng::buildLogCurve(curve, K, nullptr, blk12, 4095.0);

            const int scale = lossyScale(iso);
            cdng::HuffTablesPtr use, fresh;
            const bool build = takeTables(scale, use);
            tiled = cdng::encodeLossy(src, curve, scale, out, outEnd, tiles, use.get(),
                                      build ? &fresh : nullptr);
            if (build)
                publishTables(tiled, scale, std::move(fresh));
            if (tiled)
            {
                const size_t budget = static_cast<size_t>(
                    static_cast<double>(info.width) * info.height * 1.5 / take_compression_);
                lossyUpdate(iso, scale, tiles.total, budget, fn);
                lossy = true;
                storedBits = 12;
            }
        }

        if (tiled)
        {
            buf.offset += static_cast<uint32_t>(tiles.total);
            buf.usedSize = std::max(buf.usedSize, buf.offset);
        }
        else
            console->warn("Frame {}: compressed tiles did not fit, stored uncompressed", fn);
    }

    if (tiled)
    {
        /* already written above */
    }
    else if (write10bit_ || write12bit_)   /* source 16-bit left-aligned: pack it straight into the frame */
    {
        const uint32_t rowPacked = (info.width * (write10bit_ ? 10 : 12) + 7) / 8;
        if (buf.offset + static_cast<size_t>(rowPacked) * info.height > buf.totalSize)
            throw std::runtime_error("MemoryBuffer overflow");
        for (uint32_t y = 0; y < info.height; ++y) {
            const uint16_t *src = reinterpret_cast<const uint16_t *>(
                                    raw + y * info.stride);
            uint8_t *dst = buf.buffer + buf.offset;
            if (write10bit_)
                pack_row_16to10(src, dst, info.width);
            else
                pack_row_16to12(src, dst, info.width);
            buf.offset += rowPacked;
        }
        buf.usedSize = std::max(buf.usedSize, buf.offset);
    }
    else if (dng_info.bits == 12)
    {
        const uint32_t rowPacked = (info.width * 12 + 7) / 8;   /* 1.5 B / px */
        std::vector<uint8_t> rowBuf(rowPacked);

        for (uint32_t y = 0; y < info.height; ++y)
        {
            const uint16_t *src = reinterpret_cast<const uint16_t *>(
                                    raw + y * info.stride);
            pack_row_12bit(src, rowBuf.data(), info.width);
            write_pod(buf, rowBuf.data(), rowPacked);
        }
    }
    else if (dng_info.bits == 10)
    {
        /*
         * DNG BitsPerSample=10 is a continuous MSB-first bitstream (4 px /
         * 5 B).  Neither an unpacked 16-bit source nor a MIPI CSI-2 RAW10
         * source already has that layout, so both have to be repacked --
         * a verbatim copy here produced a diagonally-sheared image.
         */
        const bool srcPacked = bayer_formats.find(info.pixel_format)->second.packed;
        const uint32_t rowPacked = (info.width * 10 + 7) / 8;   /* 1.25 B / px */
        std::vector<uint8_t>  rowBuf(rowPacked);
        std::vector<uint16_t> lineBuf(srcPacked ? info.width : 0);

        for (uint32_t y = 0; y < info.height; ++y)
        {
            const uint16_t *src;
            if (srcPacked) {
                unpack_row_csi2p10(raw + y * info.stride, lineBuf.data(), info.width);
                src = lineBuf.data();
            } else {
                src = reinterpret_cast<const uint16_t *>(raw + y * info.stride);
            }
            pack_row_10bit(src, rowBuf.data(), info.width);
            write_pod(buf, rowBuf.data(), rowPacked);
        }
    }
    else
    {
        /* 14- or 16-bit → copy verbatim, one active row each */
        const uint32_t rowBytes = (info.width * dng_info.bits + 7) / 8;
        for (uint32_t y = 0; y < info.height; ++y)
            write_pod(buf, raw + y * info.stride, rowBytes);
    }

    /* exact size we really wrote */
    const uint32_t rawSize = buf.offset - rawOff;



    /* ──  4.  Prepare matrices  ───────────────────────────────── */
    int32_t matrixXY[18]; encode_rational_array(dng_info.CAM_XYZ, 9, matrixXY);
    int32_t neutral[6];   encode_rational_array(dng_info.NEUTRAL, 3, neutral);

    /* ──  5.  Build thumbnail IFD (SubIFD[0])  ───────────────── */
    IFDBuilder sub(dng_info.thumbWidth, dng_info.thumbHeight);
    sub.baseOffset = buf.usedSize;

    uint32_t subType = 1;                 /* reduced-res */
    uint16_t planar  = 1;
    uint16_t sampFmt = SAMPLEFORMAT_UINT;
    static const uint8_t v[4] = {1, 4, 0, 0};

    uint16_t thumbBps[3] = { 8, 8, 8 };

    sub.addEntry(254,  TIFF_LONG , 1, &subType);
    sub.addEntry(256,  TIFF_SHORT, 1, &dng_info.thumbWidth);
    sub.addEntry(257,  TIFF_SHORT, 1, &dng_info.thumbHeight);
    sub.addEntry(258,  TIFF_SHORT, thumbSpp, thumbBps);
    sub.addEntry(259,  TIFF_SHORT, 1, &dng_info.compression);
    sub.addEntry(262,  TIFF_SHORT, 1, &thumbPhot);
    sub.addEntry(273,  TIFF_LONG , 1, &thumbOff);
    sub.addEntry(278,  TIFF_SHORT, 1, &dng_info.thumbHeight);
    sub.addEntry(279,  TIFF_LONG , 1, &thumbSize);
    sub.addEntry(277,  TIFF_SHORT, 1, &thumbSpp);
    sub.addEntry(284,  TIFF_SHORT, 1, &planar);
    sub.addEntry(339,  TIFF_SHORT, 1, &sampFmt);
    sub.addEntry(0xC612, TIFF_BYTE, 4, v);
    sub.addEntry(0xC613, TIFF_BYTE, 4, v);
    std::string ucm = dng_info.ucm + '\0';
    sub.addEntry(0xC614, TIFF_ASCII, ucm.size(), ucm.data());

    sub.sortEntries(); sub.build(buf);
    const uint32_t subIFDoff = sub.baseOffset;

    /* ──  5b.  Per-frame capture metadata from libcamera  ─────── */

    // Sensor frame rate for the description text: libcamera's per-frame
    // FrameDuration (µs) when present, else the --framerate option.
    double fps_actual = *options_->framerate;
    if (auto fd = metadata.get(controls::FrameDuration); fd && *fd > 0)
        fps_actual = 1e6 / static_cast<double>(*fd);
    int32_t fpsRat[2];

    /* ------------------------------------------------------------------
    *  Choose wall-clock if the controller supplied one, otherwise
    *  fall back to the timestamp_us that came with the buffer.
    * ------------------------------------------------------------------ */
    uint64_t ts_us = wallclock_ts_us_ ? wallclock_ts_us_   // µs since epoch
                                    : timestamp_us;      // old path

    struct timeval tv;
    tv.tv_sec  = ts_us / 1'000'000;
    tv.tv_usec = ts_us % 1'000'000;

    struct tm lt_buf;
    struct tm *lt = localtime_r(&tv.tv_sec, &lt_buf);

    /* Timecode from the take's first frame (see EncodeBuffer2), counting
       the frames lost before this one, so a gap in the take is a gap in
       the timecode. File numbers stay consecutive. */
    uint8_t tc[8];
    timecodeForIndex(fn + lost, tc);

    /* FrameRate tag: the rate the take plays back at, not the measured one */
    fpsRat[0] = nominal_fps_num_;
    fpsRat[1] = nominal_fps_den_;

    /* DateTimeOriginal */
    char dateStr[20];
    strftime(dateStr, sizeof(dateStr), "%Y:%m:%d %H:%M:%S", lt);

    /* exposure / gain / white balance for this exact frame */
    uint32_t exposure_us = 0;
    if (auto exp = metadata.get(controls::ExposureTime); exp && *exp > 0)
        exposure_us = static_cast<uint32_t>(*exp);

    float analogue_gain = metadata.get(controls::AnalogueGain).value_or(0.f);
    uint16_t iso = 0;
    if (analogue_gain > 0.f)
        iso = static_cast<uint16_t>(std::min(analogue_gain * 100.f + 0.5f, 65535.f));

    std::optional<int32_t> colour_temp = metadata.get(controls::ColourTemperature);
    std::optional<float>   lux         = metadata.get(controls::Lux);
    std::optional<float>   sensor_temp = metadata.get(controls::SensorTemperature);

    /* ──  5c.  EXIF sub-IFD (exposure, ISO, capture time)  ────── */
    IFDBuilder exif(0, 0);
    exif.baseOffset = buf.usedSize;

    static const uint8_t exifVersion[4] = { '0', '2', '3', '0' };
    exif.addEntry(0x9000, TIFF_UNDEFINED, 4, exifVersion);

    if (exposure_us)
    {
        uint32_t expRat[2] = { exposure_us, 1'000'000 };
        exif.addEntry(0x829A, TIFF_RATIONAL, 1, expRat);      /* ExposureTime */
    }
    if (iso)
        exif.addEntry(0x8827, TIFF_SHORT, 1, &iso);           /* ISOSpeedRatings */

    exif.addEntry(0x9003, TIFF_ASCII, 20, dateStr);           /* DateTimeOriginal */

    exif.sortEntries(); exif.build(buf);
    const uint32_t exifIFDoff = exif.baseOffset;

    /* human-readable summary of the camera state for this frame */
    std::ostringstream desc;
    desc << "ISO " << iso;
    if (exposure_us)
    {
        desc << " | 1/" << static_cast<int>(1e6 / exposure_us + 0.5) << "s";
        if (fps_actual > 0)
            desc << " (" << std::fixed << std::setprecision(1)
                 << (360.0 * exposure_us * fps_actual / 1e6) << " deg)";
    }
    if (colour_temp)
        desc << " | WB " << *colour_temp << "K";
    desc << " | " << std::fixed << std::setprecision(3) << fps_actual << "fps";
    if (lux)
        desc << " | Lux " << std::fixed << std::setprecision(1) << *lux;
    if (sensor_temp)
        desc << " | Sensor " << std::fixed << std::setprecision(1) << *sensor_temp << "C";
    /* how this frame was stored; cinemate's PLAY browser reads it back */
    if (tiled)
        desc << " | " << (lossy ? "Lossy " + std::to_string(take_compression_) + ":1"
                                : std::string("Lossless"));
    /* frames lost so far in the take; also tells PLAY the timecode counts them */
    desc << " | Lost " << lost;

    /* ──  6.  Build main IFD-0  ──────────────────────────────── */
    IFDBuilder ifd(info.width, info.height);
    ifd.baseOffset = buf.usedSize;

    uint32_t bitsPacked = storedBits;  // upper word = 0
    uint16_t rawCompression = tiled ? 7 : COMPRESSION_NONE;   /* 7 = JPEG tiles */

    uint32_t typeFull = 0;
    uint16_t phot     = mono_ ? PHOTOMETRIC_MINISBLACK : PHOTOMETRIC_CFA;

    ifd.addEntry(254 , TIFF_LONG , 1, &typeFull);
    ifd.addEntry(256 , TIFF_LONG , 1, &info.width);
    ifd.addEntry(257 , TIFF_LONG , 1, &info.height);
    ifd.addEntry(258 , TIFF_SHORT, 1, &bitsPacked);
    ifd.addEntry(259 , TIFF_SHORT, 1, &rawCompression);
    ifd.addEntry(262 , TIFF_SHORT, 1, &phot);
    if (tiled)
    {
        const cdng::TileGrid grid = cdng::tileGrid(info.width, info.height);
        std::vector<uint32_t> tileOffsets(tiles.offsets);
        for (uint32_t &o : tileOffsets)
            o += rawOff;
        ifd.addEntry(322 , TIFF_LONG , 1, &grid.tw);                      /* TileWidth */
        ifd.addEntry(323 , TIFF_LONG , 1, &grid.th);                      /* TileLength */
        ifd.addEntry(324 , TIFF_LONG , tileOffsets.size(), tileOffsets.data());
        ifd.addEntry(325 , TIFF_LONG , tiles.bytes.size(), tiles.bytes.data());
    }
    else
    {
        ifd.addEntry(273 , TIFF_LONG , 1, &rawOff);
        ifd.addEntry(278 , TIFF_LONG , 1, &info.height);
        ifd.addEntry(279 , TIFF_LONG , 1, &rawSize);
    }
    ifd.addEntry(277 , TIFF_SHORT, 1, &dng_info.samples_per_pixel);
    ifd.addEntry(284 , TIFF_SHORT, 1, &planar);
    ifd.addEntry(339 , TIFF_SHORT, 1, &sampFmt);
    ifd.addEntry(0x014A, TIFF_LONG, 1, &subIFDoff);
    ifd.addEntry(0xC612, TIFF_BYTE, 4, v);
    ifd.addEntry(0xC613, TIFF_BYTE, 4, v);

    /*
     * ClearHDR CCMP gradation compression (imx585 AppNote §4.3). The sensor
     * applies this to the black-subtracted signal, so the knees below are in
     * black-relative units and the curve is the identity underneath the first
     * one - which is why the black level itself needs no rescaling here.
     *
     *   signal <  500          : stored 1:1
     *   500  .. 11500          : stored at 1/64   (ACMP1)
     *   11500 and above        : stored at 1/16   (ACMP2)
     *
     * Those come from the driver's ClearHDR register block and the defaults of
     * the hdr_gradient_compression_thresh / _ratio controls, and were confirmed
     * on this rig by an exposure sweep: the measured slope breaks land at code
     * black+500 and black+672, matching exactly.
     *
     * DNG applies LinearizationTable before BlackLevel/WhiteLevel, so the table
     * carries the black pedestal through and WhiteLevel becomes the linearised
     * maximum rather than 4095.
     */
    uint16_t white16 = static_cast<uint16_t>(dng_info.white);

    if (ccmp_linearize_)
    {
        /* table built in 2b; a lossy frame carries its log curve instead,
         * which already has this linearisation folded in */
        const double blk = black[0];
        if (!lossy)
            ifd.addEntry(0xC618, TIFF_SHORT, linTable.size(), linTable.data());
        white16 = linTable.back();

        /*
         * The table is 16-bit, so a curve whose linearised white point runs
         * past 65535 loses the top of its highlight range to the clamp above.
         * That is a knee-configuration problem, not a runtime one - say so
         * rather than quietly flattening highlights.
         */
        if (white16 == 65535)
            console->warn("ClearHDR linearisation clamped at 65535 - CCMP knees "
                          "{}/{} exceed what a 16-bit table can hold; highlight "
                          "gradation is being lost",
                          options_->ccmp_knee[0], options_->ccmp_knee[1]);

        /*
         * Linearising moves the white point from 4095 up to the top of the
         * companded range, roughly 16x. A converter normalising against that
         * would open the clip about four stops darker than the on-camera
         * preview, which normalises against 4095 - so the monitor would no
         * longer represent the exposure being recorded. BaselineExposure is
         * the DNG tag for exactly this: it carries the default rendering gain
         * without touching the data, so the file opens at the brightness the
         * preview showed and still holds the full highlight range above it.
         *
         * Below the first knee the stored code IS the linear value, which is
         * where a normally exposed image sits, so this single offset lines the
         * two up over the part of the range that matters.
         */
        baseline_exposure_stops_ =
            std::log2((static_cast<double>(white16) - blk) / (4095.0 - blk));
    }

    /*
     * Lossy rungs: the tiles hold GP-Log2 codes. The LinearizationTable maps
     * them back to linear on P..65535 with the pedestal P as BlackLevel, so
     * black and white normalise exactly as the uncompressed file would and
     * the signal below black (read noise) comes back unclipped.
     */
    if (lossy)
    {
        ifd.addEntry(0xC618, TIFF_SHORT, 4096, curve.inv);
        std::fill(std::begin(black), std::end(black), curve.pedestal);
        white16 = 65535;
    }

    /* black / white */
    int32_t blackRat[8];
    for (int i = 0; i < 4; ++i) { blackRat[2 * i] = black[i]; blackRat[2 * i + 1] = 1; }
    ifd.addEntry(0xC61A, TIFF_RATIONAL, 4, blackRat);
    ifd.addEntry(0xC61D, TIFF_SHORT, 1, &white16);

    /* colour matrices */
    ifd.addEntry(0xC621, TIFF_SRATIONAL, 9, matrixXY);   /* ColorMatrix1 */
    ifd.addEntry(0xC622, TIFF_SRATIONAL, 9, matrixXY);   /* ColorMatrix2 */
    uint16_t illum = 21;                                 /* D65 */
    ifd.addEntry(0xC65A, TIFF_SHORT, 1, &illum);
    ifd.addEntry(0xC65B, TIFF_SHORT, 1, &illum);
    ifd.addEntry(0xC628, TIFF_RATIONAL, 3, neutral);     /* AsShotNeutral */

    int32_t baseExp[2] = { (int32_t)std::lround(baseline_exposure_stops_ * 1000.0), 1000 };
    if (baseExp[0] != 0)
        ifd.addEntry(0xC62A, TIFF_SRATIONAL, 1, baseExp);  /* BaselineExposure */

    /* CFA pattern */
    ifd.addEntry(0xC619, TIFF_SHORT, 2, dng_info.black_level_repeat_dim);
    ifd.addEntry(0x828D, TIFF_SHORT, 2, dng_info.black_level_repeat_dim);
    ifd.addEntry(0x828E, TIFF_BYTE , 4, dng_info.bayer_order);

    /* strings */
    std::string make  = dng_info.make  + '\0';
    std::string model = dng_info.model + '\0';
    std::string soft  = dng_info.software + '\0';
    ifd.addEntry(271, TIFF_ASCII, make .size(), make .data());
    ifd.addEntry(272, TIFF_ASCII, model.size(), model.data());
    ifd.addEntry(305, TIFF_ASCII, soft .size(), soft .data());
    ifd.addEntry(0xC614, TIFF_ASCII, ucm.size(), ucm.data());

    /* ▸ CinemaDNG tag 0xC764  –  FrameRate (SRATIONAL) */
    ifd.addEntry(0xC764, TIFF_SRATIONAL, 1, fpsRat);

    /* ▸ CinemaDNG tag 0xC763  –  TimeCode (BCD) */
    ifd.addEntry(0xC763, TIFF_BYTE, 8, tc);

    /* ▸ CinemaDNG tag 0xC789  –  ReelName: the take's name, which Resolve
       shows as the clip's reel for conform. */
    std::string reelName = options_->folder + '\0';
    ifd.addEntry(0xC789, TIFF_ASCII, reelName.size(), reelName.data());

    /* DateTimeOriginal (also present in the EXIF sub-IFD) */
    ifd.addEntry(0x9003, TIFF_ASCII, 20, dateStr);

    /* EXIF sub-IFD pointer (exposure, ISO, capture time) */
    ifd.addEntry(0x8769, TIFF_LONG, 1, &exifIFDoff);

    /* CameraSerialNumber */
    std::string serial = dng_info.serial + '\0';
    if (serial.size() > 1)
        ifd.addEntry(0xC62F, TIFF_ASCII, serial.size(), serial.data());

    /* ImageDescription – human-readable camera settings summary */
    std::string descStr = desc.str() + '\0';
    ifd.addEntry(0x010E, TIFF_ASCII, descStr.size(), descStr.data());

    ifd.sortEntries(); ifd.build(buf);

    /* patch TIFF header with IFD-0 offset */
    *reinterpret_cast<uint32_t*>(buf.buffer + 4) = ifd.baseOffset;
    return buf.usedSize;
}

// ──────────────────────────────────────────────────────────────
//  Lossy rate control
// ──────────────────────────────────────────────────────────────
/*
 * Each rung is a per-frame byte budget (W * H * 1.5 / ratio, i.e. the ratio
 * against packed 12-bit), not a fixed quantiser. All workers share one scale;
 * a take starts from where the last take at this ratio and ISO settled, or
 * from a measured cold seed.
 */
int DngEncoder::lossyScale(int iso)
{
    std::lock_guard<std::mutex> lk(rc_mtx_);
    if (rc_scale_ <= 0.0)
    {
        auto it = rc_memory_.find({ take_compression_, iso });
        if (it != rc_memory_.end())
            rc_scale_ = it->second;
        else
        {
            /* cold seeds: where 4K RAW12 settled at ISO 1000 */
            rc_scale_ = take_compression_ == 3 ? 56.0 :
                        take_compression_ == 5 ? 169.0 : 273.0;
        }
    }
    return static_cast<int>(std::lround(rc_scale_));
}

void DngEncoder::lossyUpdate(int iso, int usedScale, size_t bytes, size_t budget, uint64_t fn)
{
    std::lock_guard<std::mutex> lk(rc_mtx_);
    if (!budget || !bytes || rc_scale_ <= 0.0)
        return;
    /* bytes go roughly as scale^-0.85: the scale that would have hit the
     * budget on this frame */
    const double hit = usedScale * std::pow(static_cast<double>(bytes) / budget, 1.0 / 0.85);
    /* half way there, at most 25 % a frame: four workers run on frames a
     * few apart, so a full step would overshoot */
    double next = rc_scale_ * std::sqrt(hit / rc_scale_);
    next = std::clamp(next, rc_scale_ * 0.8, rc_scale_ * 1.25);
    rc_scale_ = std::clamp(next, 10.0, 20000.0);
    rc_memory_[{ take_compression_, iso }] = rc_scale_;

    if (fn % 48 == 0)
        console->info("lossy {}:1 frame {}: scale {} -> {:.0f}, {:.2f} MB ({:.1f}:1 vs packed 12-bit)",
                      take_compression_, fn, usedScale, rc_scale_, bytes / 1e6,
                      budget * static_cast<double>(take_compression_) / bytes);
}

// ──────────────────────────────────────────────────────────────
//  Encoding image buffer
// ──────────────────────────────────────────────────────────────
void DngEncoder::encodeThread(int num)
{
    configureThreadContext("dng-enc-", static_cast<size_t>(num), encode_worker_count_, encode_affinity_, encode_nice_);
    EncodeItem encode_item;

    while (true)
    {
        /* ──  Get the next job from the queue  ───────────────── */
        {
            std::unique_lock<std::mutex> lock(encode_mutex_);
            encode_cond_var_.wait(lock, [this] {
                return stop_encode_.load(std::memory_order_acquire) || !encode_queue_.empty();
            });

            if (stop_encode_.load(std::memory_order_acquire) && encode_queue_.empty())
                break;

            encode_item = encode_queue_.front();
            encode_queue_.pop();
        }

        frames_ = encode_item.index;
        console->trace("Thread[{}] encode frame: {}", num, encode_item.index);

        /* ────────────────────────────────────────────────────── */
        /*  RAM back-pressure + aligned allocation               */
        /* ────────────────────────────────────────────────────── */
        uint8_t *mem_buf = nullptr;

        {
            /* wait until a permit is available */
            std::unique_lock<std::mutex> lk(ram_mtx_);
            ram_cv_.wait(lk, [this] { return ram_bytes_ + dng_info.buffer_size <= max_ram_bytes_; });
            ++ram_buffers_;
            ram_bytes_ += dng_info.buffer_size;
        }

        mem_buf = acquirePooledBuffer();

        if (!mem_buf)
        {
            mem_buf = frameAlloc(dng_info.buffer_size);
            if (!mem_buf)
            {
                /* Allocation failed – release the reserved permit */
                perror("mmap frame buffer");
                {
                    std::lock_guard<std::mutex> lk(ram_mtx_);
                    if (ram_buffers_ > 0)
                        --ram_buffers_;
                    ram_bytes_ -= dng_info.buffer_size;
                }
                ram_cv_.notify_one();
                continue;
            }
        }

        /* ────────────────────────────────────────────────────── */
        /*  Build the TIFF/DNG into the new buffer               */
        /* ────────────────────────────────────────────────────── */
        auto start_time = std::chrono::high_resolution_clock::now();

        bool have_thumb_snapshot = encode_item.thumb && !encode_item.thumb->empty();
        size_t tiff_size = dng_save(
            num,
            static_cast<const uint8_t *>(mem_buf),
            static_cast<const uint8_t *>(encode_item.mem),
            encode_item.info,
            have_thumb_snapshot
                ? encode_item.thumb->data()
                : static_cast<const uint8_t *>(encode_item.lomem),
            encode_item.loinfo,
            /* size of the thumbnail source: dng_save uses this to detect a
               full YUV420 snapshot (colour) vs a Y-only buffer (mono) */
            have_thumb_snapshot ? encode_item.thumb->size()
                                : (size_t)encode_item.loinfo.width * encode_item.loinfo.height,
            encode_item.met,
            encode_item.timestamp_us,
            encode_item.index,
            encode_item.lost);

        /* convert BCD timecode to string right after dng_save */
        uint8_t tc_bcd[8];
        timecodeForIndex(encode_item.index + encode_item.lost, tc_bcd);
        int hour  = ((tc_bcd[3] >> 4) & 0xF) * 10 + (tc_bcd[3] & 0xF);
        int minute= ((tc_bcd[2] >> 4) & 0xF) * 10 + (tc_bcd[2] & 0xF);
        int second= ((tc_bcd[1] >> 4) & 0xF) * 10 + (tc_bcd[1] & 0xF);
        int frame = ((tc_bcd[0] >> 4) & 0xF) * 10 + (tc_bcd[0] & 0xF);

        std::ostringstream tc;
        tc << std::setw(2) << std::setfill('0') << hour  << ':'
           << std::setw(2) << minute << ':'
           << std::setw(2) << second << ':'
           << std::setw(2) << frame;

        /* A compressed frame used a fraction of its buffer: hand the rest
         * back to the kernel and charge the take only what it holds. Past
         * the frame stays one page for the disk writer's O_DIRECT padding. */
        size_t held = dng_info.buffer_size;
        {
            const size_t page = 4096;
            const size_t keep = ((tiff_size + BLOCK_SIZE + page - 1) / page) * page;
            if (keep + ONE_MB <= dng_info.buffer_size)
            {
                madvise(mem_buf + keep, dng_info.buffer_size - keep, MADV_DONTNEED);
                held = keep;
                std::lock_guard<std::mutex> lk(ram_mtx_);
                ram_bytes_ -= dng_info.buffer_size - keep;
            }
            if (held != dng_info.buffer_size)
                ram_cv_.notify_all();
        }

        /* queue for disk writer */
        {
            DiskItem item = {
                mem_buf,
                tiff_size,
                encode_item.info,
                encode_item.met,
                encode_item.timestamp_us,
                encode_item.index,
                tc.str(),
                held
            };

            std::lock_guard<std::mutex> lock(disk_mutex_);
            disk_buffer_.push(std::move(item));
            disk_cond_var_.notify_one();
        }

        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        console->debug("Thread[{}] {} Time taken for the encode: {} ms, disk queue:{}  Size:{}",
                      num, encode_item.index, duration, disk_buffer_.size(), tiff_size);

        /* mark the camera buffer as reusable */
        input_done_callback_(nullptr);
        output_ready_callback_(encode_item.mem,
                               encode_item.size,
                               encode_item.timestamp_us,
                               true);
    }
}


//Flushing data to disk
void DngEncoder::diskThread(int num)
{
    configureThreadContext("dng-dsk-", static_cast<size_t>(num), disk_worker_count_, disk_affinity_, disk_nice_);
    DiskItem disk_item;

    while (true)
    {
        {
            std::unique_lock<std::mutex> lock(disk_mutex_);
            disk_cond_var_.wait(lock, [this] {
                return stop_disk_.load(std::memory_order_acquire) || !disk_buffer_.empty();
            });

            if (stop_disk_.load(std::memory_order_acquire) && disk_buffer_.empty())
                break;

            disk_item = disk_buffer_.front();
            disk_buffer_.pop();
        }

        std::ostringstream oss;
        oss << options_->mediaDest << '/'
            << options_->folder << '/'
            << options_->folder << '.'
            << std::setw(6) << std::setfill('0') << disk_item.index
            << ".dng";

        std::string filename = oss.str();
    
        console->trace("Thread[{}]  Save frame to disk: {}", num, disk_item.index);

        auto start_time = std::chrono::high_resolution_clock::now();

        // O_DIRECT: the frame goes from its RAM buffer to the drive by DMA.
        // Buffered writes copied every frame into the page cache and had a
        // kworker write it back, ~30% of a core at 90 fps lossless, and
        // that cache was RAM the frame pool could have held instead (the
        // pool is sized from what's free). The buffers are 4 KB aligned;
        // the write is rounded up to whole 4 KB blocks with zeros, which
        // DNG readers never look at (everything is found by offset). A
        // filesystem that refuses O_DIRECT gets the buffered write.
        uint8_t *frame = static_cast<uint8_t *>(disk_item.mem_buf);
        size_t length = disk_item.size;
        int fd = -1;
        if (direct_io_.load(std::memory_order_relaxed)) {
            fd = open(filename.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_DIRECT, 0644);
            if (fd == -1 && errno == EINVAL) {
                direct_io_.store(false, std::memory_order_relaxed);
                console->warn("No O_DIRECT on {}: buffered writes", options_->mediaDest);
            } else if (fd != -1) {
                const size_t padded = (length + BLOCK_SIZE - 1) & ~static_cast<size_t>(BLOCK_SIZE - 1);
                std::memset(frame + length, 0, padded - length);
                length = padded;
            }
        }
        if (fd == -1 && !direct_io_.load(std::memory_order_relaxed))
            fd = open(filename.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        int err = 0;

        if (fd != -1) {
            // write() may legally return short; loop until the whole
            // frame is out or the kernel reports why it can't be.
            const uint8_t *p = frame;
            size_t left = length;
            while (left > 0) {
                ssize_t n = write(fd, p, left);
                if (n < 0) {
                    if (errno == EINTR)
                        continue;
                    err = errno;
                    break;
                }
                if (n == 0) {
                    err = EIO;
                    break;
                }
                p += n;
                left -= static_cast<size_t>(n);
            }

            if (close(fd) != 0 && !err)
                err = errno;
        } else {
            err = errno;
        }

        if (err)
            reportWriteError(filename, err);
        else
        {
            written_.fetch_add(1, std::memory_order_relaxed);
            console->info("DNG written: {}", filename);
        }
        console->debug("Timecode: {}", disk_item.timecode);

        // Clean up
        releasePooledBuffer(static_cast<uint8_t *>(disk_item.mem_buf));

        {
            std::lock_guard<std::mutex> lk(ram_mtx_);
            if (ram_buffers_ > 0)
                --ram_buffers_;          // <-- give permit back
            ram_bytes_ -= std::min(ram_bytes_.load(), disk_item.held);
            ram_cv_.notify_all();
        }
        if (ram_bytes_.load() == 0 && !take_active_.load())
            trimPool();

        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        console->debug("Thread[{}] {} Time taken for the disk io: {} milliseconds", num, disk_item.index, duration);
    }
}

/* The RAW drive is ext4 mounted with commit=60, so a take's folder, file
 * names and sizes could sit uncommitted for up to a minute even though the
 * frames themselves were on the drive (O_DIRECT). A power cut in that window
 * lost the whole take: no folder at all after the reboot (2026-10-27). While
 * frames are being written, this commits the filesystem once a second, so a
 * cut loses about the last second and whatever was still queued in RAM. The
 * same commit carries the take's audio and IMU files. */
void DngEncoder::syncThread()
{
    configureThreadContext("dng-sync", 0, 1, std::nullopt, 0);
    uint64_t synced = written_.load();
    std::unique_lock<std::mutex> lk(sync_mtx_);
    while (!stop_sync_)
    {
        sync_cv_.wait_for(lk, std::chrono::seconds(1), [this] { return stop_sync_; });
        const uint64_t now = written_.load(std::memory_order_relaxed);
        if (now == synced)
            continue;
        lk.unlock();
        const int fd = open(options_->mediaDest.c_str(), O_RDONLY | O_DIRECTORY);
        if (fd >= 0)
        {
            if (syncfs(fd) != 0)
                console->warn("syncfs on {} failed: {}", options_->mediaDest, strerror(errno));
            close(fd);
        }
        synced = now;
        lk.lock();
    }
}

void DngEncoder::reportWriteError(const std::string &filename, int err)
{
    // Only the first failure of a take is reported; after a disk-full every
    // following frame fails the same way.
    int expected = 0;
    if (write_errno_.compare_exchange_strong(expected, err, std::memory_order_acq_rel))
        console->error("DNG write failed for {}: {}", filename, strerror(err));
}

void DngEncoder::clearPool()
{
    // 1) Drain any pending disk items (free their mem_bufs)
    {
        std::lock_guard<std::mutex> lock(disk_mutex_);
        while (!disk_buffer_.empty()) {
            auto &item = disk_buffer_.front();
            releasePooledBuffer(static_cast<uint8_t *>(item.mem_buf));
            // return permit
            {
                std::lock_guard<std::mutex> lk(ram_mtx_);
                if (ram_buffers_ > 0) --ram_buffers_;
                ram_bytes_ -= std::min(ram_bytes_.load(), item.held);
            }
            disk_buffer_.pop();
        }
        ram_cv_.notify_all();
    }
}

/* A take whose frames outrun the disk needs a new frame buffer for every
 * frame, and the kernel faults in and zeroes a new buffer's pages on the
 * encoder thread, mid-take. The first take after the frame size changed (an
 * empty pool) lost a few frames that way at 4K 60 uncompressed. So at the
 * start of an uncompressed take a low-priority thread fills the pool up to
 * `target` ready buffers (about a second of frames) on whatever CPU is
 * spare. Zeroing that much at once costs memory bandwidth, which a
 * compressed take at 60-90 fps can't spare (it lost 9-16 early frames),
 * and those keep up with the disk anyway, so they don't warm. */
void DngEncoder::warmPool(size_t target)
{
    /* Runs on the event loop at take start, so nothing here may wait. A pool
     * of another frame size is swapped out under the lock and freed on its
     * own thread: freeing a few hundred 14 MB buffers took the pool lock
     * long enough, on whichever encoder found them, to lose the first
     * frames of a take after a resolution change. */
    const size_t size = dng_info.buffer_size;
    if (!size)
        return;
    std::vector<uint8_t *> stale;
    {
        std::lock_guard<std::mutex> lock(buffer_pool_mutex_);
        if (pooled_buffer_size_ != size)
        {
            stale.swap(buffer_pool_);
            pooled_buffer_size_ = size;
        }
    }
    if (!stale.empty())
        std::thread([stale = std::move(stale)] {
            setpriority(PRIO_PROCESS, 0, 10);
            for (auto *ptr : stale)
                frameFree(ptr);
        }).detach();

    if (!target || stop_warm_.load() || warm_busy_.exchange(true))
        return;   /* a previous warm-up still going: leave it to finish */
    if (warm_thread_.joinable())
        warm_thread_.join();   /* finished: warm_busy_ was clear */
    const int32_t fps = std::max<int32_t>(1, nominal_fps_num_ / std::max<int32_t>(1, nominal_fps_den_));
    warm_thread_ = std::thread([this, target, size, fps] {
        configureThreadContext("dng-warm", 0, 1, std::nullopt, 10);
        struct Done { std::atomic<bool> &b; ~Done() { b.store(false); } } done{ warm_busy_ };
        /* Keep `target` ready buffers ahead of the encoders for as long as
         * the take keeps taking them, up to the pool's cap, at no more than
         * two a frame period so it doesn't hog memory bandwidth. A fresh
         * buffer faulted in (and page cache reclaimed for it) on an encoder
         * mid-take still lost 2-7 frames at 4K 60 / scope 90 uncompressed
         * when only the first second was warmed. Stops once nothing has
         * been taken for 3 s. */
        const auto pace = std::chrono::microseconds(500000 / fps);
        auto idleSince = std::chrono::steady_clock::now();
        for (size_t made = 0; made < max_ram_buffers_ && !stop_warm_.load();)
        {
            bool need;
            {
                std::lock_guard<std::mutex> lock(buffer_pool_mutex_);
                if (pooled_buffer_size_ != size)
                    return;
                need = buffer_pool_.size() < target;
            }
            if (need && ram_bytes_.load() + target * size < max_ram_bytes_)
            {
                uint8_t *b = frameAlloc(size);
                if (!b)
                    return;
                std::memset(b, 0, size);   /* fault the pages in here, not on an encoder */
                releasePooledBuffer(b);    /* into the pool (freed if the size moved on) */
                made++;
                idleSince = std::chrono::steady_clock::now();
            }
            else if (std::chrono::steady_clock::now() - idleSince > std::chrono::seconds(3))
                return;
            std::this_thread::sleep_for(pace);
        }
    });
}

/* Once a take has been written out, keep about a second of buffers for the
 * next one and free the rest off-thread. A long take grows the pool to most
 * of RAM, and keeping it left the idle camera ~750 MB for everything else. */
void DngEncoder::trimPool()
{
    const size_t keep = std::max<int32_t>(24, nominal_fps_num_ / std::max<int32_t>(1, nominal_fps_den_));
    std::vector<uint8_t *> spare;
    {
        std::lock_guard<std::mutex> lock(buffer_pool_mutex_);
        if (buffer_pool_.size() <= keep)
            return;
        spare.assign(buffer_pool_.begin() + keep, buffer_pool_.end());
        buffer_pool_.resize(keep);
    }
    console->info("Frame pool trimmed to {} buffers ({} freed)", keep, spare.size());
    std::thread([spare = std::move(spare)] {
        setpriority(PRIO_PROCESS, 0, 10);
        for (auto *ptr : spare)
            frameFree(ptr);
    }).detach();
}

/* The pool holds buffers of pooled_buffer_size_, which warmPool() moves to
 * the current frame size at each take start. A buffer of an older size
 * coming back from the disk queue is freed, never pooled. */
uint8_t *DngEncoder::acquirePooledBuffer()
{
    const size_t required_size = dng_info.buffer_size;
    if (required_size == 0)
        return nullptr;

    std::lock_guard<std::mutex> lock(buffer_pool_mutex_);
    if (pooled_buffer_size_ != required_size || buffer_pool_.empty())
        return nullptr;

    uint8_t *buffer = buffer_pool_.back();
    buffer_pool_.pop_back();
    return buffer;
}

void DngEncoder::releasePooledBuffer(uint8_t *buffer)
{
    if (!buffer)
        return;

    const size_t required_size = dng_info.buffer_size;
    bool keep = false;
    {
        std::lock_guard<std::mutex> lock(buffer_pool_mutex_);
        const size_t usable = frameSize(buffer);
        if (required_size && pooled_buffer_size_ == required_size && usable >= required_size)
        {
            buffer_pool_.push_back(buffer);
            keep = true;
        }
    }
    if (!keep)
        frameFree(buffer);
}

void DngEncoder::drainPooledBuffers()
{
    std::vector<uint8_t *> buffers;
    {
        std::lock_guard<std::mutex> lock(buffer_pool_mutex_);
        buffers.swap(buffer_pool_);
        pooled_buffer_size_ = 0;
    }

    for (auto *ptr : buffers)
        frameFree(ptr);
}
