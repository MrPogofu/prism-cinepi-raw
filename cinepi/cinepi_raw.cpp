/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2022, Csaba Nagy.
 *
 * cinepi_raw.cpp - cinepi raw dng recording app.
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "cinepi_sound.hpp"
#include "cinepi_controller.hpp"

#include "dng_encoder.hpp"
#include "output/output.hpp"
#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include "cinepi_options.hpp"
#include "preview_frame_bridge.hpp"
#include <libcamera/controls.h>



using namespace std::placeholders;

libcamera::ControlList emptyMetadata;

// Set by SIGINT/SIGTERM; the event loop saves the take and exits.
static std::atomic<bool> g_stop_requested{false};

static void request_stop(int)
{
	g_stop_requested.store(true);
}

// The main even loop for the application.
static void event_loop(CinePIRecorder &app, CinePIController &controller, CinePISound &sound)
{
	controller.start();
	controller.sync();

	sound.start();

	static auto console = spdlog::stdout_color_mt("event_loop"); 
	
	CinePiOptions *options = app.GetOptions();

	std::unique_ptr<Output> output = std::unique_ptr<Output>(Output::Create(options));
	app.SetEncodeOutputReadyCallback(std::bind(&Output::OutputReady, output.get(), _1, _2, _3, _4));
	app.SetMetadataReadyCallback(std::bind(&Output::MetadataReady, output.get(), _1));

	app.OpenCamera();
	app.SetMaxQueuedRequests(options->queue_depth);
	app.SetCaptureRtPriority(options->capture_rt_priority);
        //app.ConfigureViewfinder();
	app.StartEncoder();
	std::vector<std::shared_ptr<libcamera::Camera>> cameras = app.GetCameras();
	if (cameras.size() == 0)
    	throw std::runtime_error("no cameras available");
	// The DNG Model: --model when given (the camera's name), else the sensor.
	if (app.GetOptions()->model.empty())
		app.GetOptions()->model = app.CameraModel();

	// True once this side has stopped the current take (buffer full, write
	// error) and is waiting for the stop edge to come back through Redis.
	bool takeAborted = false;

	// Everything that has to happen when a take ends, however it ends.
	auto end_take = [&]() {
		controller.folderOpen = false;
		takeAborted = false;
		DngEncoder *enc = app.GetEncoder();
		sound.record_stop(enc->timestamps,
		                  { enc->nominalFpsNum(), enc->nominalFpsDen() },
		                  enc->timecodeStartFrames(), enc->timecodeBase(),
		                  enc->originationDate, controller.audioSyncOffsetMs(),
		                  controller.audioNoiseReductionDb());
		enc->endTake();
	};

	for (unsigned int count = 0; ; count++)
	{
		// if we change the sensor mode, restart the camera. 
		if(controller.configChanged()){
			if(controller.cameraRunning){
				app.StopCamera();
				app.Teardown();
			}
			app.ConfigureVideo(CinePIRecorder::FLAG_VIDEO_RAW, 0);
                        //app.ConfigureViewfinder();

			if (!options->ScalerCrops().empty())
			{
				/* 1. grab the set */
				const auto &streamSet = cameras[0]->streams();   // std::set<Stream*>

				/* 2. copy into a vector so we can use [i] */
				std::vector<libcamera::Stream *> streams(streamSet.begin(), streamSet.end());

				/* 3. build per-stream rectangles */
				auto fracs = options->ScalerCrops();             // already padded
				std::vector<libcamera::Rectangle> pixelRects;

				for (size_t i = 0; i < streams.size(); ++i)
				{
					libcamera::Stream *s = streams[i];           // now index-able
					const auto &cfg      = s->configuration();

					uint32_t W = cfg.size.width;
					uint32_t H = cfg.size.height;

					const auto &f = fracs[i];                    // {x,y,w,h} 0-1
					uint32_t x = static_cast<uint32_t>(f[0] * W) & ~1U;
					uint32_t y = static_cast<uint32_t>(f[1] * H) & ~1U;
					uint32_t w = static_cast<uint32_t>(f[2] * W) & ~1U;
					uint32_t h = static_cast<uint32_t>(f[3] * H) & ~1U;

					pixelRects.emplace_back(x, y, w, h);
				}

				/* 4. push the control list */
				libcamera::ControlList ctrls(cameras[0]->controls());
				ctrls.set(controls::rpi::ScalerCrops, pixelRects);
				ctrls.set(controls::rpi::StatsOutputEnable, true);   // enable AGC on new FoV
				app.SetControls(std::move(ctrls));
			}


			app.StartCamera();
			controller.cameraRunning = true;

			libcamera::StreamConfiguration const &cfg = app.RawStream()->configuration();
			console->info("Raw stream: {}x{} : {} : {}", cfg.size.width, cfg.size.height, cfg.stride, cfg.pixelFormat.toString());

			/* ------------------------------------------------------------------ *
			*  Announce that this cinepi-raw instance is fully initialised.      *
			*  Key:  cinepi_ready_<camPort>   (e.g. cinepi_ready_cam0)           *
			* ------------------------------------------------------------------ */

			if (!controller.readyAnnounced())          // still unannounced?
			{
				std::string key = "cinepi_ready_" + options->CamPort();
				controller.announceReady(key);          // store one-shot flag
			}

			app.GetEncoder()->reset_encoder();
			controller.process_stream_info(cfg);
		}

		CinePIRecorder::Msg msg = app.Wait();

		//controller.setShutterAngle(180.0);

		if (msg.type == RPiCamApp::MsgType::Quit || g_stop_requested.load())
		{
			// Power button, reboot, service stop or a mode change. Whatever
			// is still in RAM belongs to a take the operator has already
			// shot, so finish it properly before going: end the take, let
			// the encoders and disk writers empty their queues, and wait for
			// the audio to be conformed. systemd's stop timeout is the
			// backstop if something hangs.
			console->info("Stop requested: saving the take in progress before exiting");
			if (controller.forceStop() < 0)
				end_take();
			app.StopCamera();
			app.StopEncoder();
			sound.drain(std::chrono::seconds(60));
			console->info("Everything saved; exiting");
			// Skip the remaining destructors: the controller's joins a
			// Redis subscriber that blocks until the next message, which
			// could hold shutdown up until systemd kills us anyway. All
			// footage is on disk by now.
			spdlog::shutdown();
			std::fflush(nullptr);
			std::_Exit(0);
		}

		if (msg.type == RPiCamApp::MsgType::Timeout)
		{
			console->error("Device timeout detected, attempting a restart!!!");
			app.StopCamera();
			app.StartCamera();
			continue;
		}
		if (msg.type != CinePIRecorder::MsgType::RequestComplete)
			throw std::runtime_error("unrecognised message!");

		CompletedRequestPtr &completed_request = std::get<CompletedRequestPtr>(msg.payload);

		// parse the frame info metadata for the current frame, publish to redis stats channel
		controller.process(completed_request);

		// check for record trigger signal, open a new folder if rec_start or reset frame count if _rec_stop
		int trigger = controller.triggerRec();

        if (trigger > 0) {                       // recording just started
			// triggerRec() has already named and created the take's folder.
			// Creating it again here re-generated the name, and when the
			// timecode frame ticked over in between that left an empty
			// folder beside the real one (F07 empty, F08 with the frames).
			if (!controller.folderOpen)
				controller.folderOpen = create_clip_folder(app.GetOptions(), controller.getClipNumber());
            app.GetEncoder()->resetFrameCount(); // folder already open
			app.GetEncoder()->reset_encoder();
			auto fps = controller.nominalFrameRate();
			app.GetEncoder()->setNominalFrameRate(fps.first, fps.second);
			console->info("Take frame rate {}/{}", fps.first, fps.second);
            takeAborted = false;
            sound.record_start();
        }
        else if (trigger < 0) {                  // recording stopped
			end_take();
        }

		// send frame to dng encoder and save to disk
		bool nowRecording = controller.isRecording();

		if (nowRecording && controller.folderOpen && !takeAborted)
		{
			DngEncoder *enc = app.GetEncoder();
			if (int err = enc->writeError())
			{
				takeAborted = true;
				controller.abortRecording(std::string("disk write failed: ") + strerror(err));
			}
			else if (enc->buffer_full())
			{
				// The disk can't keep up and RAM is spent. Stop cleanly
				// rather than drop frames. This used to clear the pool if it
				// happened on a take's first frame, which threw away the
				// unwritten end of the previous take.
				takeAborted = true;
				controller.abortRecording("RAM buffer full");
			}
			else
			{
				app.EncodeBuffer(completed_request, app.RawStream(), app.LoresStream());
			}
		}

		// Preview rate cap: frames that are not due skip the overlay blend
		// and the display (the previewFrame stage skips its export too).
		// The rate follows the fps setting, so it is recomputed every frame.
		previewSetRate(options->framerate.value_or(completed_request->framerate),
		               options->preview_max_fps);
		if (!previewFrameDue(completed_request))
			continue;

		// blend CineMate preview overlays (focus peaking, meters, grids)
		// into the display frame. Runs after EncodeBuffer so recorded DNGs
		// and their thumbnails never contain the overlay.
		previewFrameBlendDisplay(completed_request);

		// show frame on display
		app.ShowPreview(completed_request, app.LoresStream());//app.GetMainStream());

		//console->info("Frame Number: {}", count);
	}
}

int main(int argc, char *argv[])
{
	try
	{
		CinePIRecorder app;
		CinePISound sound(&app);
		CinePIController controller(&app);
		
		CinePiOptions *options = app.GetOptions();

		if (options->Parse(argc, argv))
		{
			std::signal(SIGINT, request_stop);
			std::signal(SIGTERM, request_stop);

			options->mediaDest = "/media/RAW";
			options->rawCrop[0] = 0;
			options->rawCrop[1] = 0;
			options->rawCrop[2] = 0;
			options->rawCrop[3] = 0;

			if (options->verbose >= 2)
				options->Print();

			event_loop(app, controller, sound);
		}
	}
	catch (std::exception const &e)
	{
		LOG_ERROR("ERROR: *** " << e.what() << " ***");
		return -1;
	}
	return 0;
}
