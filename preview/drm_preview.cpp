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

#include <cstring>
#include <optional>
#include <sys/mman.h>

#include "core/options.hpp"
#include "hdmi_utils.hpp"
#include "preview.hpp"

#include <poll.h>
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
    void ShowOverlay(int fd, libcamera::Span<uint8_t> span,
                     StreamInfo const &info) override;
    void Reset() override;
    void ResetOverlay() override;

	    std::thread hotplug_thread_;
    std::atomic<bool> stop_thread_{false};

    // Return the maximum image size allowed.
    void MaxImageSize(unsigned int &w, unsigned int &h) const override
    {
        w = max_image_width_;
        h = max_image_height_;
    }

private:
	struct Buffer
	{
		Buffer() : fd(-1), size(0), bo_handle(0), fb_handle(0), map(nullptr), dumb_handle(0) {}
		int fd;
		size_t size;
		StreamInfo info;
		uint32_t bo_handle;
		unsigned int fb_handle;
		void *map;
		uint32_t dumb_handle;
	};
	void makeBuffer(int fd, size_t size, StreamInfo const &info, Buffer &buffer);
	void findCrtc();
	void findPlane();
	int drmfd_;
	int conId_;
	uint32_t crtcId_;
	int crtcIdx_;
	uint32_t planeId_;
	uint32_t overlayPlaneId_;
	uint32_t overlay_fourcc_;
	unsigned int out_fourcc_;
	unsigned int x_;
	unsigned int y_;
	unsigned int width_;
	unsigned int height_;
	unsigned int screen_width_;
	unsigned int screen_height_;
	std::map<int, Buffer> buffers_; // map the DMABUF's fd to the Buffer
	std::map<int, Buffer> overlay_buffers_; // overlay plane buffers
	int last_fd_;
	int last_overlay_fd_;
	unsigned int max_image_width_;
	unsigned int max_image_height_;
	bool first_time_;

	std::optional<uint32_t> forced_connector_;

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

	uint32_t best_plane = 0;
	uint32_t overlay_plane = 0;
	uint32_t primary_plane = 0;
	uint32_t overlay_plane_format = 0;
	bool overlay_supports_preview = false;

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

			bool supports_preview = false;
			bool supports_overlay_format = false;
			for (j = 0; j < plane->count_formats; ++j)
			{
				uint32_t fmt = plane->formats[j];
				if (fmt == out_fourcc_)
					supports_preview = true;
				if (fmt == DRM_FORMAT_ARGB8888)
				{
					supports_overlay_format = true;
					overlay_plane_format = DRM_FORMAT_ARGB8888;
				}
				else if (fmt == DRM_FORMAT_XRGB8888)
				{
					supports_overlay_format = true;
					if (overlay_plane_format != DRM_FORMAT_ARGB8888)
						overlay_plane_format = DRM_FORMAT_XRGB8888;
				}
			}

			if (!supports_preview && !supports_overlay_format)
			{
				drmModeFreePlane(plane);
				continue;
			}

			auto type = drm_plane_type(drmfd_, plane->plane_id);
			if (type && (type == "overlay" || type == "Overlay"))
			{
				if (supports_overlay_format && !overlay_plane)
				{
					overlay_plane = plane->plane_id;
				}
				if (supports_preview)
					overlay_supports_preview = true;
				if (supports_preview && !best_plane)
					best_plane = plane->plane_id;
			}
			else if (type && (type == "primary" || type == "Primary"))
			{
				if (supports_preview && !primary_plane)
					primary_plane = plane->plane_id;
			}
			else if (supports_preview && !best_plane)
			{
				best_plane = plane->plane_id;
			}

			drmModeFreePlane(plane);
		}
	}
	catch (std::exception const &e)
	{
		drmModeFreePlaneResources(planes);
		throw;
	}

	if (primary_plane)
		planeId_ = primary_plane;
	else if (best_plane)
		planeId_ = best_plane;
	else if (overlay_plane && overlay_supports_preview)
		planeId_ = overlay_plane;
	else
	{
		drmModeFreePlaneResources(planes);
		throw std::runtime_error("drm: no suitable plane found");
	}

	if (overlay_plane && overlay_plane != planeId_)
		overlayPlaneId_ = overlay_plane;
	else
		overlayPlaneId_ = 0;

	overlay_fourcc_ = overlay_plane_format;

	if (planeId_)
	{
		drm_set_property_int(drmfd_, planeId_, "zpos", 0);
	}
	if (overlayPlaneId_)
	{
		drm_set_property_int(drmfd_, overlayPlaneId_, "zpos", 1);
	}

	drmModeFreePlaneResources(planes);
}

// DrmPreview::DrmPreview(Options const *options) : Preview(options), last_fd_(-1), first_time_(true)

DrmPreview::DrmPreview(Options const *options,
                       std::optional<uint32_t> connector)
    : Preview(options)
    , forced_connector_(connector)
    , planeId_(0)
    , overlayPlaneId_(0)
    , overlay_fourcc_(DRM_FORMAT_ARGB8888)
    , last_fd_(-1)
    , last_overlay_fd_(-1)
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
}

DrmPreview::~DrmPreview()
{
	close(drmfd_);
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

static int drm_set_property_int(int fd, int plane_id, char const *name, int64_t value)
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

		if (drm_property_type_is(prop, DRM_MODE_PROP_RANGE) || drm_property_type_is(prop, DRM_MODE_PROP_SIGNED_RANGE))
		{
			if (strstr(prop->name, name))
			{
				ret = drmModeObjectSetProperty(fd, plane_id, DRM_MODE_OBJECT_PLANE, prop_id, value);
				if (ret < 0)
					LOG(1, "DrmPreview: failed to set integer value " << value << " for property " << name);
				goto done;
			}
		}

		drmModeFreeProperty(prop);
		prop = nullptr;
	}

	LOG(1, "DrmPreview: failed to find integer property " << name);
done:
	if (prop)
		drmModeFreeProperty(prop);
	if (properties)
		drmModeFreeObjectProperties(properties);
	return ret;
}

static std::optional<std::string> drm_plane_type(int fd, uint32_t plane_id)
{
	drmModeObjectPropertiesPtr properties = drmModeObjectGetProperties(fd, plane_id, DRM_MODE_OBJECT_PLANE);
	if (!properties)
		return std::nullopt;

	std::optional<std::string> type;
	for (unsigned int i = 0; i < properties->count_props; i++)
	{
		drmModePropertyPtr prop = drmModeGetProperty(fd, properties->props[i]);
		if (!prop)
			continue;

		if (drm_property_type_is(prop, DRM_MODE_PROP_ENUM) && strcmp(prop->name, "type") == 0)
		{
			uint64_t value = properties->prop_values[i];
			for (int j = 0; j < prop->count_enums; j++)
			{
				if (prop->enums[j].value == static_cast<int>(value))
				{
					type = prop->enums[j].name;
					break;
				}
			}
		}

		drmModeFreeProperty(prop);
		if (type)
			break;
	}

	drmModeFreeObjectProperties(properties);
	return type;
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

void DrmPreview::makeOverlayBuffer(int fd, size_t size, StreamInfo const &info, Buffer &buffer)
{
	buffer.fd = fd;
	buffer.size = size;
	buffer.info = info;
	buffer.bo_handle = 0;
	buffer.fb_handle = 0;
	buffer.map = nullptr;
	buffer.dumb_handle = 0;

	drm_mode_create_dumb create = {};
	create.width = info.width;
	create.height = info.height;
	create.bpp = 32;

	if (drmIoctl(drmfd_, DRM_IOCTL_MODE_CREATE_DUMB, &create) < 0)
		throw std::runtime_error("DRM_IOCTL_MODE_CREATE_DUMB failed: " + std::string(ERRSTR));

	buffer.dumb_handle = create.handle;

	uint32_t pitches[4] = { info.stride, 0, 0, 0 };
	uint32_t offsets[4] = { 0, 0, 0, 0 };
	uint32_t bo_handles[4] = { buffer.dumb_handle, 0, 0, 0 };

	if (drmModeAddFB2(drmfd_, info.width, info.height, overlay_fourcc_, bo_handles, pitches, offsets, &buffer.fb_handle, 0))
		throw std::runtime_error("drmModeAddFB2 failed for overlay: " + std::string(ERRSTR));

	drm_mode_map_dumb map = {};
	map.handle = buffer.dumb_handle;
	if (drmIoctl(drmfd_, DRM_IOCTL_MODE_MAP_DUMB, &map) < 0)
		throw std::runtime_error("DRM_IOCTL_MODE_MAP_DUMB failed: " + std::string(ERRSTR));

	buffer.map = mmap(NULL, buffer.size, PROT_READ | PROT_WRITE, MAP_SHARED, drmfd_, map.offset);
	if (buffer.map == MAP_FAILED)
		throw std::runtime_error("mmap failed for overlay buffer");
}

void DrmPreview::Show(int fd, libcamera::Span<uint8_t> span, StreamInfo const &info)
{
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

void DrmPreview::ShowOverlay(int fd, libcamera::Span<uint8_t> span, StreamInfo const &info)
{
	if (!overlayPlaneId_)
		return;

	Buffer &buffer = overlay_buffers_[fd];
	if (buffer.fd == -1)
		makeOverlayBuffer(fd, span.size(), info, buffer);

	if (!buffer.map)
		throw std::runtime_error("overlay buffer map unavailable");

	memcpy(buffer.map, span.data(), span.size());

	unsigned int x_off = 0, y_off = 0;
	unsigned int w = width_, h = height_;
	if (info.width * height_ > width_ * info.height)
		h = width_ * info.height / info.width, y_off = (height_ - h) / 2;
	else
		w = height_ * info.width / info.height, x_off = (width_ - w) / 2;

	if (drmModeSetPlane(drmfd_, overlayPlaneId_, crtcId_, buffer.fb_handle, 0, x_off + x_, y_off + y_, w, h, 0, 0,
				buffer.info.width << 16, buffer.info.height << 16))
		throw std::runtime_error("drmModeSetPlane failed for overlay: " + std::string(ERRSTR));
	if (last_overlay_fd_ >= 0)
		done_callback_(last_overlay_fd_);
	last_overlay_fd_ = fd;
}

void DrmPreview::Reset()
{
	for (auto &it : buffers_)
	{
		drmModeRmFB(drmfd_, it.second.fb_handle);
		drm_gem_close gem_close = {};
		gem_close.handle = it.second.bo_handle;
		if (drmIoctl(drmfd_, DRM_IOCTL_GEM_CLOSE, &gem_close) < 0)
			LOG(1, "DRM_IOCTL_GEM_CLOSE failed");
	}
	buffers_.clear();
	last_fd_ = -1;

	for (auto &it : overlay_buffers_)
	{
		drmModeRmFB(drmfd_, it.second.fb_handle);
		if (it.second.map)
			munmap(it.second.map, it.second.size);
		if (it.second.dumb_handle)
		{
			drm_mode_destroy_dumb destroy = {};
			destroy.handle = it.second.dumb_handle;
			drmIoctl(drmfd_, DRM_IOCTL_MODE_DESTROY_DUMB, &destroy);
		}
		drm_gem_close gem_close = {};
		gem_close.handle = it.second.bo_handle;
		if (it.second.bo_handle && drmIoctl(drmfd_, DRM_IOCTL_GEM_CLOSE, &gem_close) < 0)
			LOG(1, "DRM_IOCTL_GEM_CLOSE failed");
	}
	overlay_buffers_.clear();
	last_overlay_fd_ = -1;
	first_time_ = true;
}

void DrmPreview::ResetOverlay()
{
	for (auto &it : overlay_buffers_)
	{
		drmModeRmFB(drmfd_, it.second.fb_handle);
		if (it.second.map)
			munmap(it.second.map, it.second.size);
		if (it.second.dumb_handle)
		{
			drm_mode_destroy_dumb destroy = {};
			destroy.handle = it.second.dumb_handle;
			drmIoctl(drmfd_, DRM_IOCTL_MODE_DESTROY_DUMB, &destroy);
		}
		drm_gem_close gem_close = {};
		gem_close.handle = it.second.bo_handle;
		if (it.second.bo_handle && drmIoctl(drmfd_, DRM_IOCTL_GEM_CLOSE, &gem_close) < 0)
			LOG(1, "DRM_IOCTL_GEM_CLOSE failed");
	}
	overlay_buffers_.clear();
	last_overlay_fd_ = -1;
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

