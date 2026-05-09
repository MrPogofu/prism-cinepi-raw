/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2026, Generated for focus peaking.
 *
 * focus_peaking_stage.cpp - focus peaking overlay implementation, using OpenCV
 */

#include <algorithm>
#include <libcamera/stream.h>

#include "core/rpicam_app.hpp"

#include "post_processing_stages/post_processing_stage.hpp"

#include "opencv2/core.hpp"
#include "opencv2/imgproc.hpp"

using namespace cv;

using Stream = libcamera::Stream;

class FocusPeakingStage : public PostProcessingStage
{
public:
	FocusPeakingStage(RPiCamApp *app) : PostProcessingStage(app) {}

	char const *Name() const override;

	void Read(boost::property_tree::ptree const &params) override;

	void Configure() override;

	bool Process(CompletedRequestPtr &completed_request) override;

private:
	Stream *stream_;
	int ksize_ = 3;
	int threshold_ = 40;
	int y_boost_ = 20;
};

#define NAME "focus_peaking"

char const *FocusPeakingStage::Name() const
{
	return NAME;
}

void FocusPeakingStage::Read(boost::property_tree::ptree const &params)
{
	ksize_ = params.get<int>("ksize", 3);
	threshold_ = params.get<int>("threshold", 40);
	y_boost_ = params.get<int>("y_boost", 20);
	if (ksize_ <= 0 || ksize_ % 2 == 0)
		ksize_ = 3;
}

void FocusPeakingStage::Configure()
{
	stream_ = app_->GetMainStream();
	if (!stream_ || stream_->configuration().pixelFormat != libcamera::formats::YUV420)
		throw std::runtime_error("FocusPeakingStage: only YUV420 format supported");
}

bool FocusPeakingStage::Process(CompletedRequestPtr &completed_request)
{
	StreamInfo info = app_->GetStreamInfo(stream_);
	BufferWriteSync w(app_, completed_request->buffers[stream_]);
	libcamera::Span<uint8_t> buffer = w.Get()[0];
	uint8_t *ptr = (uint8_t *)buffer.data();

	Mat src(info.height, info.width, CV_8U, ptr, info.stride);
	Mat grad_x, grad_y;
	Sobel(src, grad_x, CV_16S, 1, 0, ksize_, 1, 0, BORDER_DEFAULT);
	Sobel(src, grad_y, CV_16S, 0, 1, ksize_, 1, 0, BORDER_DEFAULT);

	Mat abs_grad_x, abs_grad_y;
	convertScaleAbs(grad_x, abs_grad_x);
	convertScaleAbs(grad_y, abs_grad_y);

	Mat edges;
	addWeighted(abs_grad_x, 0.5, abs_grad_y, 0.5, 0, edges);
	threshold(edges, edges, threshold_, 255, THRESH_BINARY);

	int y_stride = info.stride;
	int uv_width = info.width / 2;
	int uv_height = info.height / 2;
	uint8_t *uv_plane = ptr + y_stride * info.height;
	uint8_t *u_plane = uv_plane;
	uint8_t *v_plane = uv_plane + uv_width * uv_height;

	const uint8_t red_u = 85;
	const uint8_t red_v = 255;

	for (int y = 0; y < info.height; y += 2)
	{
		for (int x = 0; x < info.width; x += 2)
		{
			bool edge_found = false;
			for (int dy = 0; dy < 2 && y + dy < info.height; ++dy)
			{
				for (int dx = 0; dx < 2 && x + dx < info.width; ++dx)
				{
					if (edges.at<uint8_t>(y + dy, x + dx) != 0)
					{
						edge_found = true;
						break;
					}
				}
				if (edge_found)
					break;
			}

			if (edge_found)
			{
				int uv_y = y / 2;
				int uv_x = x / 2;
				u_plane[uv_y * uv_width + uv_x] = red_u;
				v_plane[uv_y * uv_width + uv_x] = red_v;
				for (int dy = 0; dy < 2 && y + dy < info.height; ++dy)
				{
					for (int dx = 0; dx < 2 && x + dx < info.width; ++dx)
					{
						uint8_t &pixel = ptr[(y + dy) * y_stride + (x + dx)];
						pixel = std::min(255, pixel + y_boost_);
					}
				}
			}
		}
	}

	return false;
}

static PostProcessingStage *Create(RPiCamApp *app)
{
	return new FocusPeakingStage(app);
}

static RegisterStage reg(NAME, &Create);
