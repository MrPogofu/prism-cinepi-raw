/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2020, Raspberry Pi (Trading) Ltd.
 *
 * drm_preview.cpp - DRM-based preview window.
 */

#include <drm.h>
#include <drm_fourcc.h>
#include <drm_mode.h>
#include <xf86drm.h>
#include <xf86drmMode.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <fstream>
#include <mutex>
#include <optional>
#include <thread>

#include "core/options.hpp"
#include "hdmi_utils.hpp"
#include "preview.hpp"

#include <poll.h>
#include <pthread.h>
#include <libudev.h>

class DrmPreview : public Preview
{
public:
    DrmPreview(Options const *options,
               std::optional<uint32_t> forced_connector = std::nullopt);
    ~DrmPreview();

    // Display the buffer. You get given the fd back in the BufferDoneCallback
    // once it’s available for re‑use.
    void Show(int fd, libcamera::Span<uint8_t> span,
              StreamInfo const &info) override;

    // Reset the preview window, clearing the current buffers and being ready
    // to show new ones.
    void Reset() override;

    // Return the maximum image size allowed.
    void MaxImageSize(unsigned int &w, unsigned int &h) const override
    {
        w = max_image_width_;
        h = max_image_height_;
    }

private:
	struct Buffer
	{
		Buffer() : fd(-1) {}
		int fd;
		size_t size;
		StreamInfo info;
		uint32_t bo_handle;
		unsigned int fb_handle;
	};
	void makeBuffer(int fd, size_t size, StreamInfo const &info, Buffer &buffer);
	void findCrtc();
	void findPlane();
	int drmfd_;
	int conId_;
	uint32_t crtcId_;
	int crtcIdx_;
	uint32_t planeId_;
	unsigned int out_fourcc_;
	unsigned int x_;
	unsigned int y_;
	unsigned int width_;
	unsigned int height_;
	unsigned int screen_width_;
	unsigned int screen_height_;
	std::map<int, Buffer> buffers_; // map the DMABUF's fd to the Buffer
	int last_fd_;
	unsigned int max_image_width_;
	unsigned int max_image_height_;
	bool first_time_;

	std::optional<uint32_t> forced_connector_;

	/* Fitting the screen to whatever monitor is plugged in.
	 *
	 * The GUI is drawn by cinemate into fb0, which the kernel sizes once,
	 * for the first monitor it sees, and never resizes. When a different
	 * monitor turns up the kernel can only offer it modes that fit inside
	 * fb0 (or none at all), so a bigger monitor gets a cropped picture or
	 * a black screen. As DRM master we set the monitor's own mode instead
	 * and have the HVS scale the fb0 plane (and the preview with it) to
	 * fill the screen, keeping its aspect ratio. */
	void setupDisplayFit();
	void findPrimaryPlane();
	bool findGuiFb();
	bool probeMode(drmModeModeInfo &mode);
	void applyMode(drmModeModeInfo const &mode);
	void updateLayout();
	void addPrimaryPlane(drmModeAtomicReqPtr req);
	void applyClean(bool clean);
	void hotplugThread();
	uint32_t propId(uint32_t obj, uint32_t type, char const *name);

	bool fit_enabled_ = false;
	bool first_fit_ = true;
	bool clean_applied_ = false; // Preview::clean_layout as last put on screen
	uint32_t primaryPlaneId_ = 0;
	uint32_t guiFbId_ = 0;
	unsigned int gui_width_ = 0, gui_height_ = 0;
	// The preview rectangle cinemate asked for, in fb0 (GUI) pixels.
	unsigned int req_x_ = 0, req_y_ = 0, req_width_ = 0, req_height_ = 0;
	// fb0 -> screen: screen = offset + gui * scale
	double scale_ = 1.0;
	unsigned int off_x_ = 0, off_y_ = 0;

	std::thread hotplug_thread_;
	std::atomic<bool> stop_thread_{false};
	std::mutex pending_mutex_;
	std::optional<drmModeModeInfo> pending_mode_;
	std::atomic<bool> pending_{false};

	/* Re-create CRTC/plane mapping for the connector in `conId_`.
	Returns true on success, false if the connector is unusable
	(disconnected, no CRTC available, …).                        */
	bool bind_to_connector(uint32_t connector_id)
	{
		conId_  = connector_id;
		crtcId_ = 0;
		screen_width_ = screen_height_ = 0;

		try {
			findCrtc();          // already copes with  conId_  preset
			findPlane();
		} catch (...) {
			return false;        // keep old setup
		}
		Reset();                 // drop old frame‑buffers
		return true;
	}
};

#define ERRSTR strerror(errno)

/* A CRTC that can drive `con`, for a connected monitor the kernel left
 * switched off (fbdev found no mode of it that fits inside fb0). */
static uint32_t idle_crtc_for_connector(int fd, drmModeRes *res, drmModeConnector *con)
{
	if (con->connection != DRM_MODE_CONNECTED || !con->count_modes)
		return 0;
	for (int e = 0; e < con->count_encoders; ++e)
	{
		drmModeEncoder *enc = drmModeGetEncoder(fd, con->encoders[e]);
		if (!enc)
			continue;
		uint32_t possible = enc->possible_crtcs;
		drmModeFreeEncoder(enc);
		for (int c = 0; c < res->count_crtcs; ++c)
		{
			if (!(possible & (1u << c)))
				continue;
			drmModeCrtc *crtc = drmModeGetCrtc(fd, res->crtcs[c]);
			bool busy = crtc && crtc->mode_valid;
			if (crtc)
				drmModeFreeCrtc(crtc);
			if (!busy)
				return res->crtcs[c];
		}
	}
	return 0;
}

void DrmPreview::findCrtc()
{
    /* ------------------------------------------------------------
     * 1.  Get all resources
     * ---------------------------------------------------------- */
    drmModeRes *res = drmModeGetResources(drmfd_);
    if (!res)
        throw std::runtime_error(
            "drmModeGetResources failed: " + std::string(ERRSTR));

    max_image_width_  = res->max_width;
    max_image_height_ = res->max_height;

	/* the loops below need an index that survives several scopes */
	int i = 0;

    /* ------------------------------------------------------------
     * 2.  Was a connector forced by the caller?
     *      –>  translate it into a CRTC + screen size.
     * ---------------------------------------------------------- */
    if (forced_connector_)
        conId_ = *forced_connector_;          // user‑requested connector id

    if (conId_)
    {
        for (int i = 0; i < res->count_connectors; ++i)
        {
            if (res->connectors[i] != static_cast<uint32_t>(conId_))
                continue;                      // not the one we need

            drmModeConnector *con =
                drmModeGetConnector(drmfd_, conId_);
            if (!con)
                break;                         // fall back to auto‑detect

            if (con->encoder_id)
            {
                drmModeEncoder *enc =
                    drmModeGetEncoder(drmfd_, con->encoder_id);
                if (enc && enc->crtc_id)
                {
                    crtcId_ = enc->crtc_id;

                    if (drmModeCrtc *crtc =
                            drmModeGetCrtc(drmfd_, crtcId_))
                    {
                        screen_width_  = crtc->width;
                        screen_height_ = crtc->height;
                        drmModeFreeCrtc(crtc);
                    }
                }
                if (enc)
                    drmModeFreeEncoder(enc);
            }
            if (!crtcId_)
                crtcId_ = idle_crtc_for_connector(drmfd_, res, con);
            drmModeFreeConnector(con);
            break;                             // handled the forced connector
        }
    }

    /* ------------------------------------------------------------
     * 3.  If no connector (or CRTC) determined yet, fall back to
     *     the original “pick first active connector” logic.
     * ---------------------------------------------------------- */
    
	 if (!conId_)
    {
        LOG(2, "No connector ID specified.  Choosing default from list:");

		for (i = 0; i < res->count_connectors; i++)
		{
			drmModeConnector *con = drmModeGetConnector(drmfd_, res->connectors[i]);
			drmModeEncoder *enc = NULL;
			drmModeCrtc *crtc = NULL;

			if (con->encoder_id)
			{
				enc = drmModeGetEncoder(drmfd_, con->encoder_id);
				if (enc->crtc_id)
				{
					crtc = drmModeGetCrtc(drmfd_, enc->crtc_id);
				}
			}

			if (!conId_ && crtc)
			{
				conId_ = con->connector_id;
				crtcId_ = crtc->crtc_id;
			}

			if (crtc)
			{
				screen_width_ = crtc->width;
				screen_height_ = crtc->height;
			}

			LOG(2, "Connector " << con->connector_id << " (crtc " << (crtc ? crtc->crtc_id : 0) << "): type "
								<< con->connector_type << ", " << (crtc ? crtc->width : 0) << "x"
								<< (crtc ? crtc->height : 0) << (conId_ == (int)con->connector_id ? " (chosen)" : ""));

			if (con->encoder_id)
			{
				drmModeFreeEncoder(enc);
				if (enc->crtc_id)
				{
					drmModeFreeCrtc(crtc);
				}
			}
			drmModeFreeConnector(con);
		}

		// Nothing lit: take a connected monitor the kernel left dark, and
		// let setupDisplayFit() give it a mode.
		for (i = 0; !conId_ && i < res->count_connectors; i++)
		{
			drmModeConnector *con = drmModeGetConnector(drmfd_, res->connectors[i]);
			if (!con)
				continue;
			if (uint32_t crtc_id = idle_crtc_for_connector(drmfd_, res, con))
			{
				conId_ = con->connector_id;
				crtcId_ = crtc_id;
				LOG(1, "DrmPreview: connector " << conId_ << " is connected but dark, using crtc " << crtc_id);
			}
			drmModeFreeConnector(con);
		}

		if (!conId_)
		{
			drmModeFreeResources(res);
			throw std::runtime_error("No suitable enabled connector found");
		}
	}

	crtcIdx_ = -1;

	for (i = 0; i < res->count_crtcs; ++i)
	{
		if (crtcId_ == res->crtcs[i])
		{
			crtcIdx_ = i;
			break;
		}
	}

	if (crtcIdx_ == -1)
	{
		drmModeFreeResources(res);
		throw std::runtime_error("drm: CRTC " + std::to_string(crtcId_) + " not found");
	}

	if (res->count_connectors <= 0)
	{
		drmModeFreeResources(res);
		throw std::runtime_error("drm: no connectors");
	}

	drmModeConnector *c;
	c = drmModeGetConnector(drmfd_, conId_);
	if (!c)
	{
		drmModeFreeResources(res);
		throw std::runtime_error("drmModeGetConnector failed: " + std::string(ERRSTR));
	}

	if (!c->count_modes)
	{
		drmModeFreeConnector(c);
		drmModeFreeResources(res);
		throw std::runtime_error("connector supports no mode");
	}

	if (options_->fullscreen || width_ == 0 || height_ == 0)
	{
		drmModeCrtc *crtc = drmModeGetCrtc(drmfd_, crtcId_);
		x_ = crtc->x;
		y_ = crtc->y;
		width_ = crtc->width;
		height_ = crtc->height;
		drmModeFreeCrtc(crtc);
	}

	drmModeFreeConnector(c);
	drmModeFreeResources(res);
}

void DrmPreview::findPlane()
{
	drmModePlaneResPtr planes;
	drmModePlanePtr plane;
	unsigned int i;
	unsigned int j;

	planes = drmModeGetPlaneResources(drmfd_);
	if (!planes)
		throw std::runtime_error("drmModeGetPlaneResources failed: " + std::string(ERRSTR));

	try
	{
		for (i = 0; i < planes->count_planes; ++i)
		{
			plane = drmModeGetPlane(drmfd_, planes->planes[i]);
			if (!plane)
				throw std::runtime_error("drmModeGetPlane failed: " + std::string(ERRSTR));

			if (!(plane->possible_crtcs & (1 << crtcIdx_)))
			{
				drmModeFreePlane(plane);
				continue;
			}

			for (j = 0; j < plane->count_formats; ++j)
			{
				if (plane->formats[j] == out_fourcc_)
				{
					break;
				}
			}

			if (j == plane->count_formats)
			{
				drmModeFreePlane(plane);
				continue;
			}

			planeId_ = plane->plane_id;

			drmModeFreePlane(plane);
			break;
		}
	}
	catch (std::exception const &e)
	{
		drmModeFreePlaneResources(planes);
		throw;
	}

	drmModeFreePlaneResources(planes);
}

// DrmPreview::DrmPreview(Options const *options) : Preview(options), last_fd_(-1), first_time_(true)

DrmPreview::DrmPreview(Options const *options,
                       std::optional<uint32_t> connector)
    : Preview(options)
    , forced_connector_(connector)
    , last_fd_(-1)
    , first_time_(true)

{
	drmfd_ = drmOpen("vc4", NULL);
	if (drmfd_ < 0)
		throw std::runtime_error("drmOpen failed: " + std::string(ERRSTR));

	x_ = options_->preview_x;
	y_ = options_->preview_y;
	width_ = options_->preview_width;
	height_ = options_->preview_height;
	screen_width_ = 0;
	screen_height_ = 0;

	try
	{
		if (!drmIsMaster(drmfd_))
			throw std::runtime_error("DRM preview unavailable - not master");

		conId_ = 0;
		findCrtc();
		out_fourcc_ = DRM_FORMAT_YUV420;
		findPlane();
	}
	catch (std::exception const &e)
	{
		close(drmfd_);
		throw;
	}

	// Default behaviour here is to go fullscreen.
	if (options_->fullscreen || width_ == 0 || height_ == 0 || x_ + width_ > screen_width_ ||
		y_ + height_ > screen_height_)
	{
		x_ = y_ = 0;
		width_ = screen_width_;
		height_ = screen_height_;
	}

	// Without display fitting the "GUI" is just the screen, 1:1.
	req_x_ = x_;
	req_y_ = y_;
	req_width_ = width_;
	req_height_ = height_;
	gui_width_ = screen_width_;
	gui_height_ = screen_height_;
	clean_applied_ = Preview::clean_layout;
	setupDisplayFit();
	updateLayout();
}

DrmPreview::~DrmPreview()
{
	stop_thread_ = true;
	if (hotplug_thread_.joinable())
		hotplug_thread_.join();
	close(drmfd_);
}

uint32_t DrmPreview::propId(uint32_t obj, uint32_t type, char const *name)
{
	uint32_t id = 0;
	drmModeObjectPropertiesPtr props = drmModeObjectGetProperties(drmfd_, obj, type);
	if (!props)
		return 0;
	for (unsigned int i = 0; i < props->count_props && !id; i++)
	{
		drmModePropertyPtr prop = drmModeGetProperty(drmfd_, props->props[i]);
		if (prop && !strcmp(prop->name, name))
			id = prop->prop_id;
		if (prop)
			drmModeFreeProperty(prop);
	}
	drmModeFreeObjectProperties(props);
	return id;
}

void DrmPreview::findPrimaryPlane()
{
	drmModePlaneResPtr planes = drmModeGetPlaneResources(drmfd_);
	if (!planes)
		return;
	for (unsigned int i = 0; i < planes->count_planes && !primaryPlaneId_; i++)
	{
		drmModePlanePtr plane = drmModeGetPlane(drmfd_, planes->planes[i]);
		if (!plane)
			continue;
		if (plane->possible_crtcs & (1u << crtcIdx_))
		{
			drmModeObjectPropertiesPtr props =
				drmModeObjectGetProperties(drmfd_, plane->plane_id, DRM_MODE_OBJECT_PLANE);
			for (unsigned int j = 0; props && j < props->count_props; j++)
			{
				drmModePropertyPtr prop = drmModeGetProperty(drmfd_, props->props[j]);
				if (prop && !strcmp(prop->name, "type") && props->prop_values[j] == DRM_PLANE_TYPE_PRIMARY)
					primaryPlaneId_ = plane->plane_id;
				if (prop)
					drmModeFreeProperty(prop);
			}
			if (props)
				drmModeFreeObjectProperties(props);
		}
		drmModeFreePlane(plane);
	}
	drmModeFreePlaneResources(planes);
}

/* Find the framebuffer the kernel made for fb0, which is what cinemate
 * draws the GUI into. Normally it is already on our primary plane; if the
 * kernel left the screen dark it is on no plane, so look it up by size. */
bool DrmPreview::findGuiFb()
{
	std::ifstream f("/sys/class/graphics/fb0/virtual_size");
	unsigned int w = 0, h = 0;
	char comma;
	if (!(f >> w >> comma >> h) || !w || !h)
		return false;

	auto matches = [&](uint32_t id) {
		drmModeFBPtr fb = drmModeGetFB(drmfd_, id);
		if (!fb)
			return false;
		bool ok = fb->width == w && fb->height == h;
		// As master we are handed a GEM handle we don't want; drop it.
		if (fb->handle)
		{
			drm_gem_close gem_close = {};
			gem_close.handle = fb->handle;
			drmIoctl(drmfd_, DRM_IOCTL_GEM_CLOSE, &gem_close);
		}
		drmModeFreeFB(fb);
		return ok;
	};

	if (drmModePlanePtr plane = drmModeGetPlane(drmfd_, primaryPlaneId_))
	{
		if (plane->fb_id && matches(plane->fb_id))
			guiFbId_ = plane->fb_id;
		drmModeFreePlane(plane);
	}
	for (uint32_t id = 1; !guiFbId_ && id < 16384; id++)
		if (matches(id))
			guiFbId_ = id;

	if (!guiFbId_)
		return false;
	gui_width_ = w;
	gui_height_ = h;
	return true;
}

/* Probe the monitor (reads its EDID) and choose the mode to drive it in:
 * its preferred mode, or if that is bigger than 1080p (a 4K monitor) the
 * biggest progressive mode up to 1920x1080, closest to 60 Hz. The HVS
 * scaling and HDMI bandwidth for a 4K desktop aren't worth it for a GUI
 * drawn at fb0 size, and the monitor scales 1080p up well enough. */
bool DrmPreview::probeMode(drmModeModeInfo &mode)
{
	constexpr unsigned int max_w = 1920, max_h = 1080;
	drmModeConnector *con = drmModeGetConnector(drmfd_, conId_);
	if (!con)
		return false;
	bool found = false;
	if (con->connection == DRM_MODE_CONNECTED && con->count_modes)
	{
		auto fits = [&](drmModeModeInfo const &m) {
			return m.hdisplay <= max_w && m.vdisplay <= max_h && !(m.flags & DRM_MODE_FLAG_INTERLACE);
		};
		auto better = [](drmModeModeInfo const &a, drmModeModeInfo const &b) {
			unsigned int area_a = a.hdisplay * a.vdisplay, area_b = b.hdisplay * b.vdisplay;
			if (area_a != area_b)
				return area_a > area_b;
			return std::abs((int)a.vrefresh - 60) < std::abs((int)b.vrefresh - 60);
		};
		for (int i = 0; i < con->count_modes && !found; i++)
		{
			if ((con->modes[i].type & DRM_MODE_TYPE_PREFERRED) && fits(con->modes[i]))
			{
				mode = con->modes[i];
				found = true;
			}
		}
		for (int i = 0; i < con->count_modes && !found; i++)
		{
			if (!fits(con->modes[i]))
				continue;
			bool best = true;
			for (int j = 0; j < con->count_modes && best; j++)
				best = !(fits(con->modes[j]) && better(con->modes[j], con->modes[i]));
			if (best)
			{
				mode = con->modes[i];
				found = true;
			}
		}
		if (!found)
		{
			mode = con->modes[0];
			found = true;
		}
	}
	drmModeFreeConnector(con);
	return found;
}

void DrmPreview::updateLayout()
{
	if (!screen_width_ || !screen_height_ || !gui_width_ || !gui_height_)
		return;
	scale_ = std::min((double)screen_width_ / gui_width_, (double)screen_height_ / gui_height_);
	off_x_ = (screen_width_ - (unsigned int)std::lround(gui_width_ * scale_)) / 2;
	off_y_ = (screen_height_ - (unsigned int)std::lround(gui_height_ * scale_)) / 2;
	if (clean_applied_)
	{
		// Whole screen; Show() letterboxes to the frame's aspect ratio.
		x_ = y_ = 0;
		width_ = screen_width_;
		height_ = screen_height_;
		return;
	}
	x_ = off_x_ + std::lround(req_x_ * scale_);
	y_ = off_y_ + std::lround(req_y_ * scale_);
	width_ = std::lround(req_width_ * scale_);
	height_ = std::lround(req_height_ * scale_);
}

/* Drive the monitor in `mode` with the GUI scaled to fit. Nothing is
 * touched when the screen already shows the GUI as it should, which is
 * the normal case of a camera booted on the monitor it is still using. */
void DrmPreview::applyMode(drmModeModeInfo const &mode)
{
	bool same_mode = false, primary_ok = false;
	if (drmModeCrtc *crtc = drmModeGetCrtc(drmfd_, crtcId_))
	{
		drmModeModeInfo const &cur = crtc->mode;
		same_mode = crtc->mode_valid && cur.hdisplay == mode.hdisplay && cur.vdisplay == mode.vdisplay &&
					cur.clock == mode.clock && cur.htotal == mode.htotal && cur.vtotal == mode.vtotal &&
					cur.flags == mode.flags;
		drmModeFreeCrtc(crtc);
	}
	if (drmModePlanePtr plane = drmModeGetPlane(drmfd_, primaryPlaneId_))
	{
		primary_ok = clean_applied_ ? plane->fb_id == 0
									: plane->fb_id == guiFbId_ && plane->crtc_id == crtcId_;
		drmModeFreePlane(plane);
	}

	screen_width_ = mode.hdisplay;
	screen_height_ = mode.vdisplay;
	double old_scale = scale_;
	unsigned int old_x = off_x_, old_y = off_y_;
	updateLayout();

	// The kernel draws fb0 1:1 from the top-left corner, so that is only
	// right when fb0 is exactly the screen size, or when we placed it.
	bool identity = mode.hdisplay == gui_width_ && mode.vdisplay == gui_height_;
	bool placed_by_us = scale_ == old_scale && off_x_ == old_x && off_y_ == old_y && !first_fit_;
	if (same_mode && primary_ok && (clean_applied_ || identity || placed_by_us))
	{
		first_fit_ = false;
		return;
	}

	uint32_t blob = 0;
	if (drmModeCreatePropertyBlob(drmfd_, &mode, sizeof(mode), &blob))
	{
		LOG(1, "DrmPreview: can't create mode blob: " << ERRSTR);
		return;
	}

	unsigned int dst_w = std::lround(gui_width_ * scale_), dst_h = std::lround(gui_height_ * scale_);
	uint32_t conn_obj = conId_;
	drmModeAtomicReqPtr req = drmModeAtomicAlloc();
	auto add = [&](uint32_t obj, uint32_t type, char const *name, uint64_t value) {
		if (uint32_t id = propId(obj, type, name))
			drmModeAtomicAddProperty(req, obj, id, value);
		else
			LOG(1, "DrmPreview: no property " << name);
	};
	add(crtcId_, DRM_MODE_OBJECT_CRTC, "MODE_ID", blob);
	add(crtcId_, DRM_MODE_OBJECT_CRTC, "ACTIVE", 1);
	add(conn_obj, DRM_MODE_OBJECT_CONNECTOR, "CRTC_ID", crtcId_);
	addPrimaryPlane(req);
	// Take the preview off until the next frame puts it in its new place.
	add(planeId_, DRM_MODE_OBJECT_PLANE, "FB_ID", 0);
	add(planeId_, DRM_MODE_OBJECT_PLANE, "CRTC_ID", 0);

	int ret = drmModeAtomicCommit(drmfd_, req, DRM_MODE_ATOMIC_ALLOW_MODESET, nullptr);
	drmModeAtomicFree(req);
	drmModeDestroyPropertyBlob(drmfd_, blob);

	if (ret)
		LOG(1, "DrmPreview: setting " << mode.hdisplay << "x" << mode.vdisplay << "@" << mode.vrefresh
									 << " failed: " << ERRSTR);
	else
		LOG(1, "DrmPreview: screen " << mode.hdisplay << "x" << mode.vdisplay << "@" << mode.vrefresh << ", GUI "
									 << gui_width_ << "x" << gui_height_ << " scaled to " << dst_w << "x" << dst_h
									 << "+" << off_x_ << "+" << off_y_ << ", preview " << width_ << "x" << height_
									 << "+" << x_ << "+" << y_);
	first_fit_ = false;
}

/* The GUI plane: fb0 scaled into place, or off for clean HDMI, so the
 * letterbox bars round a non-16:9 picture are black whatever is in fb0. */
void DrmPreview::addPrimaryPlane(drmModeAtomicReqPtr req)
{
	auto add = [&](char const *name, uint64_t value) {
		if (uint32_t id = propId(primaryPlaneId_, DRM_MODE_OBJECT_PLANE, name))
			drmModeAtomicAddProperty(req, primaryPlaneId_, id, value);
	};
	if (clean_applied_)
	{
		add("FB_ID", 0);
		add("CRTC_ID", 0);
		return;
	}
	add("FB_ID", guiFbId_);
	add("CRTC_ID", crtcId_);
	add("SRC_X", 0);
	add("SRC_Y", 0);
	add("SRC_W", (uint64_t)gui_width_ << 16);
	add("SRC_H", (uint64_t)gui_height_ << 16);
	add("CRTC_X", off_x_);
	add("CRTC_Y", off_y_);
	add("CRTC_W", std::lround(gui_width_ * scale_));
	add("CRTC_H", std::lround(gui_height_ * scale_));
}

void DrmPreview::applyClean(bool clean)
{
	clean_applied_ = clean;
	updateLayout();
	if (fit_enabled_)
	{
		drmModeAtomicReqPtr req = drmModeAtomicAlloc();
		addPrimaryPlane(req);
		if (drmModeAtomicCommit(drmfd_, req, 0, nullptr))
			LOG(1, "DrmPreview: switching the GUI plane " << (clean ? "off" : "on") << " failed: " << ERRSTR);
		drmModeAtomicFree(req);
	}
	LOG(1, "DrmPreview: clean HDMI " << (clean ? "on" : "off") << ", preview " << width_ << "x" << height_ << "+"
								   << x_ << "+" << y_);
}

void DrmPreview::setupDisplayFit()
{
	if (drmSetClientCap(drmfd_, DRM_CLIENT_CAP_ATOMIC, 1))
	{
		LOG(1, "DrmPreview: no atomic modesetting, the screen won't follow monitor changes");
		return;
	}
	findPrimaryPlane();
	if (!primaryPlaneId_ || !findGuiFb())
	{
		LOG(1, "DrmPreview: no fb0 on the primary plane, the screen won't follow monitor changes");
		return;
	}

	// cinemate places the preview in fb0 pixels; full screen otherwise.
	req_x_ = options_->preview_x;
	req_y_ = options_->preview_y;
	req_width_ = options_->preview_width;
	req_height_ = options_->preview_height;
	if (options_->fullscreen || !req_width_ || !req_height_ || req_x_ + req_width_ > gui_width_ ||
		req_y_ + req_height_ > gui_height_)
	{
		req_x_ = req_y_ = 0;
		req_width_ = gui_width_;
		req_height_ = gui_height_;
	}
	fit_enabled_ = true;

	drmModeModeInfo mode;
	if (probeMode(mode))
		applyMode(mode);

	hotplug_thread_ = std::thread(&DrmPreview::hotplugThread, this);
}

/* Watch for HDMI hotplug. The probe (an EDID read) happens here so the
 * preview thread never waits on it; Show() applies the result. */
void DrmPreview::hotplugThread()
{
	pthread_setname_np(pthread_self(), "drm-hotplug");
	struct udev *udev = udev_new();
	struct udev_monitor *mon = udev ? udev_monitor_new_from_netlink(udev, "udev") : nullptr;
	if (!mon)
	{
		LOG(1, "DrmPreview: can't watch for monitor changes (udev)");
		if (udev)
			udev_unref(udev);
		return;
	}
	udev_monitor_filter_add_match_subsystem_devtype(mon, "drm", nullptr);
	udev_monitor_enable_receiving(mon);
	struct pollfd pfd = { udev_monitor_get_fd(mon), POLLIN, 0 };

	while (!stop_thread_)
	{
		if (poll(&pfd, 1, 500) <= 0 || !(pfd.revents & POLLIN))
			continue;
		struct udev_device *dev = udev_monitor_receive_device(mon);
		if (!dev)
			continue;
		char const *hotplug = udev_device_get_property_value(dev, "HOTPLUG");
		bool is_hotplug = hotplug && !strcmp(hotplug, "1");
		udev_device_unref(dev);
		if (!is_hotplug)
			continue;

		drmModeModeInfo mode;
		if (probeMode(mode))
		{
			LOG(1, "DrmPreview: monitor connected, wants " << mode.hdisplay << "x" << mode.vdisplay << "@"
														   << mode.vrefresh);
			std::lock_guard<std::mutex> lock(pending_mutex_);
			pending_mode_ = mode;
			pending_ = true;
		}
		else
			LOG(1, "DrmPreview: monitor disconnected");
	}
	udev_monitor_unref(mon);
	udev_unref(udev);
}

// DRM doesn't seem to have userspace definitions of its enums, but the properties
// contain enum-name-to-value tables. So the code below ends up using strings and
// searching for name matches. I suppose it works...

static void get_colour_space_info(std::optional<libcamera::ColorSpace> const &cs, char const *&encoding,
								  char const *&range)
{
	static char const encoding_601[] = "601", encoding_709[] = "709";
	static char const range_limited[] = "limited", range_full[] = "full";
	encoding = encoding_601;
	range = range_limited;

	if (cs == libcamera::ColorSpace::Sycc)
		range = range_full;
	else if (cs == libcamera::ColorSpace::Smpte170m)
		/* all good */;
	else if (cs == libcamera::ColorSpace::Rec709)
		encoding = encoding_709;
	else
		LOG(1, "DrmPreview: unexpected colour space " << libcamera::ColorSpace::toString(cs));
}

static int drm_set_property(int fd, int plane_id, char const *name, char const *val)
{
	drmModeObjectPropertiesPtr properties = nullptr;
	drmModePropertyPtr prop = nullptr;
	int ret = -1;
	properties = drmModeObjectGetProperties(fd, plane_id, DRM_MODE_OBJECT_PLANE);

	for (unsigned int i = 0; i < properties->count_props; i++)
	{
		int prop_id = properties->props[i];
		prop = drmModeGetProperty(fd, prop_id);
		if (!prop)
			continue;

		if (!drm_property_type_is(prop, DRM_MODE_PROP_ENUM) || !strstr(prop->name, name))
		{
			drmModeFreeProperty(prop);
			prop = nullptr;
			continue;
		}

		// We have found the right property from its name, now search the enum table
		// for the numerical value that corresponds to the value name that we have.
		for (int j = 0; j < prop->count_enums; j++)
		{
			if (!strstr(prop->enums[j].name, val))
				continue;

			ret = drmModeObjectSetProperty(fd, plane_id, DRM_MODE_OBJECT_PLANE, prop_id, prop->enums[j].value);
			if (ret < 0)
				LOG(1, "DrmPreview: failed to set value " << val << " for property " << name);
			goto done;
		}

		LOG(1, "DrmPreview: failed to find value " << val << " for property " << name);
		goto done;
	}

	LOG(1, "DrmPreview: failed to find property " << name);
done:
	if (prop)
		drmModeFreeProperty(prop);
	if (properties)
		drmModeFreeObjectProperties(properties);
	return ret;
}

static void setup_colour_space(int fd, int plane_id, std::optional<libcamera::ColorSpace> const &cs)
{
	char const *encoding, *range;
	get_colour_space_info(cs, encoding, range);

	drm_set_property(fd, plane_id, "COLOR_ENCODING", encoding);
	drm_set_property(fd, plane_id, "COLOR_RANGE", range);
}

void DrmPreview::makeBuffer(int fd, size_t size, StreamInfo const &info, Buffer &buffer)
{
	if (first_time_)
	{
		first_time_ = false;

		setup_colour_space(drmfd_, planeId_, info.colour_space);
	}

	buffer.fd = fd;
	buffer.size = size;
	buffer.info = info;

	if (drmPrimeFDToHandle(drmfd_, fd, &buffer.bo_handle))
		throw std::runtime_error("drmPrimeFDToHandle failed for fd " + std::to_string(fd));

	uint32_t offsets[4] =
		{ 0, info.stride * info.height, info.stride * info.height + (info.stride / 2) * (info.height / 2) };
	uint32_t pitches[4] = { info.stride, info.stride / 2, info.stride / 2 };
	uint32_t bo_handles[4] = { buffer.bo_handle, buffer.bo_handle, buffer.bo_handle };

	if (drmModeAddFB2(drmfd_, info.width, info.height, out_fourcc_, bo_handles, pitches, offsets, &buffer.fb_handle, 0))
		throw std::runtime_error("drmModeAddFB2 failed: " + std::string(ERRSTR));
}

void DrmPreview::Show(int fd, libcamera::Span<uint8_t> span, StreamInfo const &info)
{
	if (fit_enabled_ && pending_.exchange(false))
	{
		std::optional<drmModeModeInfo> mode;
		{
			std::lock_guard<std::mutex> lock(pending_mutex_);
			mode.swap(pending_mode_);
		}
		if (mode)
			applyMode(*mode);
	}
	if (Preview::clean_layout != clean_applied_)
		applyClean(Preview::clean_layout);

	Buffer &buffer = buffers_[fd];
	if (buffer.fd == -1)
		makeBuffer(fd, span.size(), info, buffer);

	unsigned int x_off = 0, y_off = 0;
	unsigned int w = width_, h = height_;
	if (info.width * height_ > width_ * info.height)
		h = width_ * info.height / info.width, y_off = (height_ - h) / 2;
	else
		w = height_ * info.width / info.height, x_off = (width_ - w) / 2;

	if (drmModeSetPlane(drmfd_, planeId_, crtcId_, buffer.fb_handle, 0, x_off + x_, y_off + y_, w, h, 0, 0,
						buffer.info.width << 16, buffer.info.height << 16))
		throw std::runtime_error("drmModeSetPlane failed: " + std::string(ERRSTR));
	if (last_fd_ >= 0)
		done_callback_(last_fd_);
	last_fd_ = fd;
}

void DrmPreview::Reset()
{
	for (auto &it : buffers_)
	{
		drmModeRmFB(drmfd_, it.second.fb_handle);
		// Apparently a "bo_handle" is a "gem" thing, and it needs closing. It feels like there
		// ought be an API to match "drmPrimeFDToHandle" for this, but I can only find an ioctl.
		drm_gem_close gem_close = {};
		gem_close.handle = it.second.bo_handle;
		if (drmIoctl(drmfd_, DRM_IOCTL_GEM_CLOSE, &gem_close) < 0)
			// I have no idea what this would mean, so complain and try to carry on...
			LOG(1, "DRM_IOCTL_GEM_CLOSE failed");
	}
	buffers_.clear();
	last_fd_ = -1;
	first_time_ = true;
}

// Forward declaration of the real helper that also accepts an
// already‑resolved connector id.
Preview *make_drm_preview(const Options *opts,
	       std::optional<uint32_t> forced_connector = std::nullopt);
	
	/* Compatibility wrapper kept for preview/preview.cpp.  It looks at the
	 * generic Options::hdmi_port value, translates HDMI‑port → DRM connector,
	 * and delegates to the helper above. */
Preview *make_drm_preview(const Options *opts)
{

int port = opts->hdmi_port;        // −1  → “no explicit request”

auto connector = drm_connector_id_for_port(port);

LOG(1, "HDMI request " << port
<< ", selected connector "
<< (connector ? static_cast<int>(*connector) : -1));

return new DrmPreview(opts, connector);
}

