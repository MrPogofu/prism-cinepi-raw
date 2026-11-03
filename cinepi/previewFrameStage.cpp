/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * previewFrameStage.cpp - shared-memory bridge for the live preview frame.
 *
 * Exposes the preview (lores) stream to external processes (CineMate) via a
 * POSIX shared-memory segment, and blends an RGBA overlay written by the
 * external process back onto the frame before it reaches the display.
 *
 * Shared-memory layout (little endian, see header struct below):
 *
 *   [ PreviewShmHeader | YUV420 frame copy | RGBA8888 overlay ]
 *
 * Frame export uses a seqlock: frame_seq is odd while the writer (this
 * stage) is copying, even when the data is stable. Readers must check
 * frame_seq before and after copying and retry on mismatch/odd values.
 *
 * The overlay is written by the reader process using overlay_seq with the
 * same odd/even convention. This stage keeps a private copy of the last
 * overlay it read whole, and blends that: a frame that lands while the
 * reader is rewriting it shows the previous overlay instead of none, which
 * used to blink the grids and meters off for a frame. Nothing is blended
 * while overlay_enable == 0.
 *
 * Enable in the post-processing JSON:
 *
 *   "previewFrame": {
 *       "shm_name": "/cinepi_preview",   // optional, default shown
 *       "stream": "lores",               // "lores" (default) or "main"
 *       "export_frames": true,           // copy frames out for readers
 *       "blend_overlay": true            // blend reader overlay onto preview
 *   }
 */

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <libcamera/formats.h>
#include <libcamera/stream.h>

#include "core/frame_info.hpp"
#include "core/rpicam_app.hpp"
#include "post_processing_stages/post_processing_stage.hpp"
#include "preview_frame_bridge.hpp"

#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>

using Stream = libcamera::Stream;

#define NAME "previewFrame"

// "CPFB" in little-endian byte order
static constexpr uint32_t PREVIEW_SHM_MAGIC = 0x42465043;
static constexpr uint32_t PREVIEW_SHM_VERSION = 1;

static constexpr uint32_t FRAME_FORMAT_YUV420 = 1;
static constexpr uint32_t OVERLAY_FORMAT_RGBA8888 = 1;

struct PreviewShmHeader
{
	uint32_t magic;            //   0
	uint32_t version;          //   4
	uint32_t header_bytes;     //   8
	uint32_t format;           //  12  FRAME_FORMAT_*
	uint32_t width;            //  16  frame width in pixels
	uint32_t height;           //  20
	uint32_t stride;           //  24  Y-plane stride in bytes (chroma = stride/2)
	uint32_t frame_bytes;      //  28  bytes actually copied last frame
	volatile uint64_t frame_seq;   //  32  seqlock, odd = writer busy
	uint64_t frame_count;      //  40  monotonically increasing frame counter
	uint64_t timestamp_us;     //  48  CLOCK_MONOTONIC of the copy
	uint32_t frame_offset;     //  56  byte offset of frame data from shm base
	uint32_t frame_capacity;   //  60
	uint32_t overlay_offset;   //  64  byte offset of overlay data
	uint32_t overlay_capacity; //  68
	uint32_t overlay_width;    //  72  overlay geometry (same as frame)
	uint32_t overlay_height;   //  76
	uint32_t overlay_stride;   //  80  bytes per overlay row (width * 4)
	uint32_t overlay_format;   //  84  OVERLAY_FORMAT_*
	volatile uint32_t overlay_enable; //  88  reader sets 1 when overlay has content
	volatile uint32_t overlay_seq;    //  92  seqlock for overlay writes (reader side)
	uint32_t flags;            //  96
	uint32_t reserved[7];      // 100
};                             // 128 bytes total

static_assert(sizeof(PreviewShmHeader) == 128, "PreviewShmHeader layout changed");

static uint64_t monotonic_us()
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return uint64_t(ts.tv_sec) * 1000000ULL + ts.tv_nsec / 1000;
}

class previewFrameStage : public PostProcessingStage
{
public:
	previewFrameStage(RPiCamApp *app);
	~previewFrameStage();

	char const *Name() const override;
	void Read(boost::property_tree::ptree const &params) override;
	void Configure() override;
	bool Process(CompletedRequestPtr &completed_request) override;
	void Teardown() override;

	// display-only overlay blend, invoked from the event loop between
	// EncodeBuffer() and ShowPreview() via previewFrameBlendDisplay()
	void BlendDisplay(CompletedRequestPtr &completed_request);

private:
	void unmapShm();
	bool refreshOverlayCopy();
	void blendOverlay(uint8_t *frame, const uint8_t *ov);

	std::shared_ptr<spdlog::logger> console;

	Stream *stream_ = nullptr;
	StreamInfo info_;

	std::string shm_name_ = "/cinepi_preview";
	std::string stream_choice_ = "lores";
	bool export_frames_ = true;
	bool blend_overlay_ = true;

	int shm_fd_ = -1;
	uint8_t *shm_base_ = nullptr;
	size_t shm_size_ = 0;
	PreviewShmHeader *hdr_ = nullptr;

	// last overlay read whole, and the overlay_seq it was read at; new
	// overlays are read into overlay_scratch_ and swapped in when whole
	std::vector<uint8_t> overlay_copy_;
	std::vector<uint8_t> overlay_scratch_;
	uint32_t overlay_copy_seq_ = 0;
	bool overlay_copy_valid_ = false;
};

char const *previewFrameStage::Name() const
{
	return NAME;
}

previewFrameStage::previewFrameStage(RPiCamApp *app) : PostProcessingStage(app)
{
	console = spdlog::stdout_color_mt(NAME);
}

static void unregisterBridge(previewFrameStage *stage);

previewFrameStage::~previewFrameStage()
{
	unregisterBridge(this);
	unmapShm();
}

void previewFrameStage::Read(boost::property_tree::ptree const &params)
{
	shm_name_ = params.get<std::string>("shm_name", shm_name_);
	stream_choice_ = params.get<std::string>("stream", stream_choice_);
	export_frames_ = params.get<bool>("export_frames", export_frames_);
	blend_overlay_ = params.get<bool>("blend_overlay", blend_overlay_);

	if (!shm_name_.empty() && shm_name_[0] != '/')
		shm_name_ = "/" + shm_name_;
}

void previewFrameStage::unmapShm()
{
	if (shm_base_)
	{
		munmap(shm_base_, shm_size_);
		shm_base_ = nullptr;
		hdr_ = nullptr;
		shm_size_ = 0;
	}
	if (shm_fd_ >= 0)
	{
		close(shm_fd_);
		shm_fd_ = -1;
	}
}

void previewFrameStage::Configure()
{
	stream_ = (stream_choice_ == "main") ? app_->GetMainStream() : app_->LoresStream();
	if (!stream_ && stream_choice_ != "main")
	{
		console->warn("no lores stream configured, falling back to main stream");
		stream_ = app_->GetMainStream();
	}
	if (!stream_)
	{
		console->error("no usable stream, previewFrame stage disabled");
		return;
	}

	info_ = app_->GetStreamInfo(stream_);

	if (stream_->configuration().pixelFormat != libcamera::formats::YUV420)
	{
		console->error("stream is not YUV420 ({}), previewFrame stage disabled",
					   stream_->configuration().pixelFormat.toString());
		stream_ = nullptr;
		return;
	}

	// YUV420: stride*height for Y plus half again for interleaved-plane
	// chroma. Add one extra chroma plane of headroom for padded buffers.
	uint32_t frame_capacity = info_.stride * info_.height * 2;
	uint32_t overlay_stride = info_.width * 4;
	uint32_t overlay_capacity = overlay_stride * info_.height;

	size_t total = sizeof(PreviewShmHeader) + frame_capacity + overlay_capacity;
	size_t page = sysconf(_SC_PAGESIZE);
	total = (total + page - 1) & ~(page - 1);

	unmapShm();

	shm_fd_ = shm_open(shm_name_.c_str(), O_CREAT | O_RDWR, 0666);
	if (shm_fd_ < 0)
	{
		console->error("shm_open({}) failed: {}", shm_name_, strerror(errno));
		return;
	}
	// shm_open honours the umask; make sure external (CineMate) processes
	// can map the segment read/write regardless.
	fchmod(shm_fd_, 0666);

	if (ftruncate(shm_fd_, total) < 0)
	{
		console->error("ftruncate({}) failed: {}", shm_name_, strerror(errno));
		unmapShm();
		return;
	}

	shm_base_ = (uint8_t *)mmap(nullptr, total, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
	if (shm_base_ == MAP_FAILED)
	{
		console->error("mmap({}) failed: {}", shm_name_, strerror(errno));
		shm_base_ = nullptr;
		unmapShm();
		return;
	}
	shm_size_ = total;
	hdr_ = (PreviewShmHeader *)shm_base_;

	// (Re)initialise the header. Mark the segment busy while we do it so a
	// reader attached across a camera restart never consumes half a header.
	hdr_->frame_seq = 1;
	__sync_synchronize();

	hdr_->magic = PREVIEW_SHM_MAGIC;
	hdr_->version = PREVIEW_SHM_VERSION;
	hdr_->header_bytes = sizeof(PreviewShmHeader);
	hdr_->format = FRAME_FORMAT_YUV420;
	hdr_->width = info_.width;
	hdr_->height = info_.height;
	hdr_->stride = info_.stride;
	hdr_->frame_bytes = 0;
	hdr_->frame_count = 0;
	hdr_->timestamp_us = monotonic_us();
	hdr_->frame_offset = sizeof(PreviewShmHeader);
	hdr_->frame_capacity = frame_capacity;
	hdr_->overlay_offset = sizeof(PreviewShmHeader) + frame_capacity;
	hdr_->overlay_capacity = overlay_capacity;
	hdr_->overlay_width = info_.width;
	hdr_->overlay_height = info_.height;
	hdr_->overlay_stride = overlay_stride;
	hdr_->overlay_format = OVERLAY_FORMAT_RGBA8888;
	hdr_->overlay_enable = 0; // geometry may have changed; reader must rewrite
	hdr_->overlay_seq = 0;
	hdr_->flags = 0;
	memset(hdr_->reserved, 0, sizeof(hdr_->reserved));

	// Clear stale overlay pixels from a previous configuration.
	memset(shm_base_ + hdr_->overlay_offset, 0, overlay_capacity);
	overlay_copy_.assign(overlay_capacity, 0);
	overlay_scratch_.assign(overlay_capacity, 0);
	overlay_copy_valid_ = false;

	__sync_synchronize();
	hdr_->frame_seq = 2;

	console->info("preview bridge ready on {}: {}x{} stride {} ({} KiB)",
				  shm_name_, info_.width, info_.height, info_.stride, total / 1024);
}

// Blend the RGBA overlay from shared memory onto the YUV420 frame in place.
// Straight (non-premultiplied) alpha, BT.601 limited-range conversion.
void previewFrameStage::blendOverlay(uint8_t *frame, const uint8_t *ov)
{
	const uint32_t w = std::min(hdr_->overlay_width, hdr_->width);
	const uint32_t h = std::min(hdr_->overlay_height, hdr_->height);
	const uint32_t ystride = hdr_->stride;
	const uint32_t cstride = ystride / 2;
	const uint32_t ovstride = hdr_->overlay_stride;

	uint8_t *Y = frame;
	uint8_t *U = Y + ystride * hdr_->height;
	uint8_t *V = U + cstride * (hdr_->height / 2);

	for (uint32_t y = 0; y < h; y++)
	{
		const uint32_t *row = (const uint32_t *)(ov + y * ovstride);
		uint8_t *yrow = Y + y * ystride;
		uint8_t *urow = U + (y / 2) * cstride;
		uint8_t *vrow = V + (y / 2) * cstride;

		for (uint32_t x = 0; x < w; x++)
		{
			uint32_t px = row[x]; // little endian: A<<24 | B<<16 | G<<8 | R
			uint32_t a = px >> 24;
			if (!a)
				continue;

			int r = px & 0xFF, g = (px >> 8) & 0xFF, b = (px >> 16) & 0xFF;

			int oy = ((66 * r + 129 * g + 25 * b) >> 8) + 16;
			// Opaque pixels (false colour covers the whole frame) skip the
			// divide.
			yrow[x] = a == 255 ? (uint8_t)oy : (uint8_t)((oy * a + yrow[x] * (255 - a)) / 255);

			// chroma is 2x2 subsampled; blend once per block
			if (!(x & 1) && !(y & 1))
			{
				int ou = ((-38 * r - 74 * g + 112 * b) >> 8) + 128;
				int ovv = ((112 * r - 94 * g - 18 * b) >> 8) + 128;
				uint32_t cx = x / 2;
				if (a == 255)
				{
					urow[cx] = (uint8_t)ou;
					vrow[cx] = (uint8_t)ovv;
				}
				else
				{
					urow[cx] = (uint8_t)((ou * a + urow[cx] * (255 - a)) / 255);
					vrow[cx] = (uint8_t)((ovv * a + vrow[cx] * (255 - a)) / 255);
				}
			}
		}
	}
}

// Copy the shared overlay into overlay_copy_ when the reader has published a
// new one. Same seqlock as the frame export, other way round: skip while
// overlay_seq is odd, and throw the copy away if it moved while we read.
// Either way the previous copy stays, so the blend always has a whole
// overlay. Costs one memcpy per overlay update (10 fps), not per frame.
bool previewFrameStage::refreshOverlayCopy()
{
	uint32_t seq = hdr_->overlay_seq;
	if ((seq & 1) || (overlay_copy_valid_ && seq == overlay_copy_seq_))
		return overlay_copy_valid_;

	__sync_synchronize();
	size_t n = std::min(overlay_scratch_.size(), (size_t)hdr_->overlay_capacity);
	memcpy(overlay_scratch_.data(), shm_base_ + hdr_->overlay_offset, n);
	__sync_synchronize();

	if (hdr_->overlay_seq == seq)
	{
		overlay_copy_.swap(overlay_scratch_);
		overlay_copy_seq_ = seq;
		overlay_copy_valid_ = true;
	}
	return overlay_copy_valid_;
}

bool previewFrameStage::Process(CompletedRequestPtr &completed_request)
{
	if (!stream_ || !hdr_ || !export_frames_)
		return false;
	if (!previewFrameDue(completed_request))
		return false;

	// Export the *clean* frame. Post-processing runs before the event loop
	// hands the frame to the encoder and the display, so readers analysing
	// it (focus peaking, zebras) never see the overlay, and the DNG encoder
	// snapshots its thumbnail before the overlay is blended in.
	BufferReadSync r(app_, completed_request->buffers[stream_]);
	libcamera::Span<uint8_t> buffer = r.Get()[0];

	hdr_->frame_seq++; // odd: writer busy
	__sync_synchronize();

	size_t n = std::min(buffer.size(), (size_t)hdr_->frame_capacity);
	memcpy(shm_base_ + hdr_->frame_offset, buffer.data(), n);
	hdr_->frame_bytes = n;
	hdr_->timestamp_us = monotonic_us();
	hdr_->frame_count++;

	__sync_synchronize();
	hdr_->frame_seq++; // even: stable

	return false;
}

// Called from the cinepi_raw event loop, after EncodeBuffer() (the DNG
// thumbnail has been snapshotted by then) and just before ShowPreview().
// Blending here means overlays reach the HDMI preview only — recorded
// frames and their embedded thumbnails stay clean, so overlays are safe
// to leave on while recording.
void previewFrameStage::BlendDisplay(CompletedRequestPtr &completed_request)
{
	if (!stream_ || !hdr_ || !blend_overlay_)
		return;
	if (!hdr_->overlay_enable || !refreshOverlayCopy())
		return;

	BufferWriteSync w(app_, completed_request->buffers[stream_]);
	blendOverlay(w.Get()[0].data(), overlay_copy_.data());
}

void previewFrameStage::Teardown()
{
	unmapShm();
}

// ── event-loop bridge ────────────────────────────────────────────────────
// The stage is instantiated by the post-processing framework (from the
// JSON config), but the display blend has to run from the event loop after
// the encoder snapshot. A process-wide registration lets cinepi_raw.cpp
// reach the active stage without owning it.

#include "preview_frame_bridge.hpp"

#include <atomic>
#include <cmath>
#include <mutex>

namespace
{
std::mutex g_bridge_mutex;
previewFrameStage *g_bridge = nullptr;
std::atomic<unsigned int> g_preview_every{1};
}

void previewSetRate(double sensor_fps, double max_fps)
{
	unsigned int every = 1;
	// The small margin keeps a sensor rate that sits on the cap (30.0 vs
	// 30) at every frame instead of flipping to every other.
	if (max_fps > 0.0 && sensor_fps > 0.0)
		every = std::max(1u, static_cast<unsigned int>(std::ceil(sensor_fps / max_fps - 1e-3)));
	g_preview_every.store(every, std::memory_order_relaxed);
}

bool previewFrameDue(CompletedRequestPtr const &completed_request)
{
	unsigned int every = g_preview_every.load(std::memory_order_relaxed);
	return every <= 1 || completed_request->sequence % every == 0;
}

static void unregisterBridge(previewFrameStage *stage)
{
	std::lock_guard<std::mutex> lock(g_bridge_mutex);
	if (g_bridge == stage)
		g_bridge = nullptr;
}

void previewFrameBlendDisplay(CompletedRequestPtr &completed_request)
{
	std::lock_guard<std::mutex> lock(g_bridge_mutex);
	if (g_bridge)
		g_bridge->BlendDisplay(completed_request);
}

static PostProcessingStage *Create(RPiCamApp *app)
{
	previewFrameStage *stage = new previewFrameStage(app);
	std::lock_guard<std::mutex> lock(g_bridge_mutex);
	g_bridge = stage;
	return stage;
}

static RegisterStage reg(NAME, &Create);
