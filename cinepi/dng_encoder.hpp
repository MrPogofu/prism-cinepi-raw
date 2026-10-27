#pragma once
#ifndef DNG_ENCODER_H
#define DNG_ENCODER_H

#include <condition_variable>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>
#include <array>
#include <map>
#include <memory> // for std::shared_ptr
#include <string>
#include <atomic>
#include <cmath>
#include <optional>

#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include "encoder/encoder.hpp"
#include "raw_options.hpp"
#include "cdng_codec.hpp"
#include "cinepi_frameinfo.hpp"	


class DngEncoder : public Encoder
{
public:
	DngEncoder(RawOptions const *options);
	~DngEncoder();
	
	/* NEW – let the controller push µs-since-epoch for each frame */
    void setWallClockTimestamp(uint64_t us);   // µs since 1970-01-01

	// Encode the given buffer.
	void EncodeBuffer(int fd, size_t size, void *mem, StreamInfo const &info, int64_t timestamp_us) override;
	void EncodeBuffer2(int fd, size_t size, void *mem, StreamInfo const &info, size_t losize, void *lomem, StreamInfo const &loinfo, int64_t timestamp_us, CompletedRequest::ControlList const &metadata);
	void resetFrameCount(){
		timestamps.clear();
		lost_frames_.store(0, std::memory_order_relaxed);
		timeline_ = 0.0;
		take_id_.fetch_add(1, std::memory_order_relaxed);
		originationTimeCode.fill(0);
		originationDate.fill(0);
		tc_start_frames_ = -1;
		index_ = 0;
		write_errno_.store(0, std::memory_order_release);
	}

	/* errno of the first failed DNG write since the take started (disk
	 * full, drive gone, ...), or 0. The event loop stops the take on it. */
	int writeError() const { return write_errno_.load(std::memory_order_acquire); }

	/* Frame rate the take is meant to play back at (e.g. 24/1 or
	 * 24000/1001). Written as the CinemaDNG FrameRate and used as the
	 * timecode base, rather than the sensor's measured rate, which is
	 * only ever close to it. Set before the first frame of a take. */
	void setNominalFrameRate(int32_t num, int32_t den){
		nominal_fps_num_ = num;
		nominal_fps_den_ = den;
	}
	int32_t nominalFpsNum() const { return nominal_fps_num_; }
	int32_t nominalFpsDen() const { return nominal_fps_den_; }
	/* Timecode base in whole frames per second (24 for 23.976, NDF). */
	int timecodeBase() const {
		return (nominal_fps_num_ + nominal_fps_den_ - 1) / nominal_fps_den_;
	}
	/* First frame's timecode, as frames since midnight at timecodeBase(),
	 * or -1 before the first frame of a take. */
	int64_t timecodeStartFrames() const { return tc_start_frames_; }
	/* BCD SMPTE timecode (frames, secs, mins, hours) of frame idx. */
	void timecodeForIndex(uint64_t idx, uint8_t out[8]) const;

	size_t dng_save(int thread_num,
		const uint8_t *mem_buf,
		const uint8_t *raw,
		const StreamInfo &info,
		const uint8_t *lomem,
		const StreamInfo &loinfo,
		size_t losize,
		const libcamera::ControlList &metadata,
		int64_t timestamp_us,
		uint64_t fn,
		uint64_t lost = 0);

	/* RAM the take is holding, in whole frame buffers (what maxRamBuffers()
	 * counts), for the GUI's RAM gauge */
	int bufferSize(){
		const size_t frame = dng_info.buffer_size;
		return frame ? static_cast<int>((ram_bytes_.load() + frame - 1) / frame) : 0;
	}
	uint64_t getFrameCount(){
		return frames_;
	}

	uint16_t photometric;
	uint16_t samples_per_pixel;
	uint8_t timecode[8];

	/* Log a frame's sensor timestamp and count the frames missing from the
	 * take's timeline before it: ones the sensor delivered that never
	 * reached us (the pipeline had no free request), and, if the sensor
	 * isn't running at the take's rate at all (a mode that can't reach it,
	 * an exposure longer than the frame), the frames it never made. The
	 * timeline advances by each gap over the sensor's own FrameDuration,
	 * so 23.976 vs 23.9856 doesn't drift; it falls back to the nominal
	 * period when FrameDuration is missing or more than 2% off it.
	 * Called on the event loop, before EncodeBuffer2. */
	void log_ts(int64_t ts, int64_t frame_duration_us = 0){
		if (!timestamps.empty() && ts > timestamps.back()) {
			const double nominal_ns = 1e9 * nominal_fps_den_ / nominal_fps_num_;
			double period_ns = frame_duration_us * 1e3;
			if (period_ns <= 0 || std::fabs(period_ns / nominal_ns - 1.0) > 0.02)
				period_ns = nominal_ns;
			timeline_ += (ts - timestamps.back()) / period_ns;
			const long long lost = std::llround(timeline_) - static_cast<long long>(timestamps.size());
			if (lost > static_cast<long long>(lost_frames_.load(std::memory_order_relaxed)))
				lost_frames_.store(static_cast<uint64_t>(lost), std::memory_order_relaxed);
		}
		timestamps.push_back(ts);
	}
	/* Frames lost so far in this take. */
	uint64_t lostFrames() const { return lost_frames_.load(std::memory_order_relaxed); }
	/* Goes up by one at every take start, so a reader can tell which
	 * take a lostFrames value belongs to. */
	uint32_t takeId() const { return take_id_.load(std::memory_order_relaxed); }

	void setup_encoder(libcamera::StreamConfiguration const &cfg, libcamera::StreamConfiguration const &lo_cfg, CompletedRequest::ControlList const &metadata);
	bool initialized(){
		return encoder_initialized_;
	}
	void reset_encoder(){
		encoder_initialized_ = false;
		take_active_ = true;
	}
	/* recording stopped: once the last frame is written the pool shrinks */
	void endTake(){
		take_active_ = false;
		if (ram_bytes_.load() == 0)
			trimPool();
	}
    bool buffer_full()           // inline definition
    {
        std::lock_guard<std::mutex> lk(ram_mtx_);
        // The pool is sized when the encoder is configured for a take;
        // until then there is nothing to be full.
        if (!encoder_initialized_ || max_ram_bytes_ == 0)
            return false;
        return ram_bytes_ + 2 * dng_info.buffer_size >= max_ram_bytes_;
    }

	bool mono_ = false;

	std::vector<int64_t> timestamps;
	std::array<uint8_t, 8> originationTimeCode;
	std::array<uint16_t, 3> originationDate;

	/* ---- PUBLIC: number of frame buffers that fit in RAM ---- */
	size_t maxRamBuffers() const { return max_ram_buffers_; }

	/// Drain any queued frames and free their buffers so that
	/// buffer_full() will return false again.
	void clearPool();

private:
    /* NEW – cached wall-clock timestamp (0 = not set yet) */
    uint64_t wallclock_ts_us_ { 0 };

    int32_t nominal_fps_num_ { 24 };
    int32_t nominal_fps_den_ { 1 };
    int64_t tc_start_frames_ { -1 };

    /* ──  NEW: in-RAM buffer accounting  ─────────────────────── */
    std::atomic<size_t>   ram_buffers_{0};   /* # TIFF blocks living in RAM   */
    size_t                max_ram_buffers_{0}; /* max_ram_bytes_ in whole frame buffers */
    /* The cap is in bytes: a compressed frame only keeps the pages it
     * used (the rest of its buffer is handed back after encoding), so a
     * lossless take fits twice the frames an uncompressed one does. */
    std::atomic<size_t>   ram_bytes_{0};
    size_t                max_ram_bytes_{0};
    std::atomic<int>      write_errno_{0};
    std::atomic<bool>     direct_io_{true};  /* O_DIRECT frame writes, until the filesystem refuses one */
    std::atomic<uint64_t> lost_frames_{0};
    double timeline_ = 0.0;   // this frame's place in the take, in frame periods (event loop only)
    std::atomic<uint32_t> take_id_{0};
    void reportWriteError(const std::string &filename, int err);
    std::mutex            ram_mtx_;
    std::condition_variable ram_cv_;

    bool raw_packed_in_ = false;   /* true if DMA already delivers packed rows */

    bool write12bit_{false};
    bool write10bit_{false};
    /* imx585 ClearHDR CCMP emits companded codes; needs a DNG LinearizationTable */
    bool ccmp_linearize_{false};
    /* default rendering gain that lines a linearised clip up with the preview */
    double baseline_exposure_stops_{0.0};

    /* Compressed CinemaDNG for this take, latched in setup_encoder() from
     * the "compress" key: 0 uncompressed, 1 lossless, 3/5/7 lossy ratio. */
    int take_compression_{0};
    /* thumbnail decimation: 1, or 2 for compressed takes */
    uint32_t thumb_step_{1};
    /* Lossy rate control: one quantiser scale shared by the encode workers,
     * moved after each frame towards the take's byte budget, and remembered
     * per ratio and ISO so the next take starts where this one settled. */
    std::mutex rc_mtx_;
    double rc_scale_{0.0};
    std::map<std::pair<int, int>, double> rc_memory_;
    int lossyScale(int iso);
    void lossyUpdate(int iso, int usedScale, size_t bytes, size_t budget, uint64_t fn);
    /* Huffman tables carried between frames (see cdng_codec.hpp). One
     * worker at a time rebuilds them from its own frame; the rest code in a
     * single pass with the current set. */
    std::mutex tables_mtx_;
    cdng::HuffTablesPtr tables_;
    int tables_scale_{0};
    uint64_t tables_frame_{0};
    bool tables_building_{false};

    /* ──  Reusable encoded-buffer pool  ───────────────────── */
    std::vector<uint8_t *> buffer_pool_;
    std::mutex              buffer_pool_mutex_;
    size_t                  pooled_buffer_size_{0};

    std::thread             warm_thread_;
    std::atomic<bool>       stop_warm_{false};
    std::atomic<bool>       warm_busy_{false};
    void     warmPool(size_t target);
    void     trimPool();
    std::thread             sync_thread_;
    std::mutex              sync_mtx_;
    std::condition_variable sync_cv_;
    bool                    stop_sync_{false};
    std::atomic<uint64_t>   written_{0};   /* frames on disk, for syncThread */
    std::atomic<bool>       take_active_{false};

    uint8_t *acquirePooledBuffer();
    void     releasePooledBuffer(uint8_t *buffer);
    void     drainPooledBuffers();

    std::shared_ptr<spdlog::logger> console;

        void encodeThread(int num);
        void diskThread(int num);
        void syncThread();
        void stopThreads();
        void configureThreadContext(const std::string &name,
                                     size_t index,
                                     size_t total,
                                     const std::optional<std::vector<int>> &affinity,
                                     const std::optional<int> &nice_value);

        bool encoder_initialized_;
	struct DngInfo
{
	uint8_t bits;

	uint32_t white;
	float black;
	float black_levels[4];

	float NEUTRAL[3];
	float ANALOGBALANCE[3];

	short cfa_repeat_pattern_dim[2];
	uint16_t black_level_repeat_dim[2];
	char bayer_order[4];

    float CAM_XYZ[9];     // daylight matrix
    float CAM_XYZ2[9];    // tungsten / second matrix   ← NEW

	uint16_t offset_y_start;
	uint16_t offset_y_end;
	uint16_t offset_x_start;
	uint16_t offset_x_end;
	float bppf;
	uint16_t byte_offset_x;

	uint16_t t_height;
	uint16_t t_width;

	uint16_t photometric;
	uint16_t samples_per_pixel;
	uint8_t timecode[8];

	unsigned int compression;

	size_t buffer_size;

	uint8_t thumbType;
	uint16_t thumbWidth;
	uint16_t thumbHeight;
	uint16_t thumbPhotometric;
	uint16_t thumbBitsPerSample;
	uint16_t thumbSamplesPerPixel;

	std::string make;
	std::string model;
	std::string serial;
	std::string ucm;
	std::string software;
};

	DngInfo dng_info;
	unsigned int max_buffer_frames;

	bool encodeCheck_;
        bool resetCount_;
        uint64_t index_;
        uint64_t frames_;

    RawOptions const *options_;

        size_t encode_worker_count_ { 0 };
        size_t disk_worker_count_   { 0 };
        std::vector<std::thread> encode_threads_;
        std::vector<std::thread> disk_threads_;
        std::atomic<bool> stop_encode_ { false };
        std::atomic<bool> stop_disk_   { false };
        std::optional<std::vector<int>> encode_affinity_;
        std::optional<std::vector<int>> disk_affinity_;
        std::optional<int> encode_nice_;
        std::optional<int> disk_nice_;

        struct EncodeItem
        {

                void *mem;
        size_t size;
		StreamInfo info;
		void *lomem;
		size_t losize;
		StreamInfo loinfo;
		// Contiguous stride-free snapshot of the lores frame (full YUV420
		// when the source buffer holds one, otherwise Y plane only), taken
		// synchronously in EncodeBuffer2. The DNG thumbnail is built from
		// this copy instead of the live lores buffer, which the display path
		// may overwrite with preview overlays before the encode workers run.
		std::shared_ptr<std::vector<uint8_t>> thumb;
		CompletedRequest::ControlList met;
		int64_t timestamp_us;
		uint64_t index;
		uint64_t lost;   // frames lost in the take up to and including this one
	};
	std::queue<EncodeItem> encode_queue_;
	std::mutex encode_mutex_;
        std::condition_variable encode_cond_var_;

        struct DiskItem
        {
                void *mem_buf;
                size_t size;
                StreamInfo info;
                CompletedRequest::ControlList met;
                int64_t timestamp_us;
                uint64_t index;
                std::string timecode;
                size_t held;   /* bytes of RAM this frame is charged */
        };
        std::queue<DiskItem> disk_buffer_;
        std::mutex disk_mutex_;
        std::condition_variable disk_cond_var_;
};

#endif
