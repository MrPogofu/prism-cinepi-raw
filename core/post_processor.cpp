/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2021, Raspberry Pi (Trading) Limited
 *
 * post_processor.cpp - Post processor implementation.
 */

#include <iostream>

#include "core/rpicam_app.hpp"
#include "core/post_processor.hpp"

#include "post_processing_stages/post_processing_stage.hpp"

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>

PostProcessor::PostProcessor(RPiCamApp *app) : app_(app)
{
}

PostProcessor::~PostProcessor()
{
}

void PostProcessor::Read(std::string const &filename)
{
	boost::property_tree::ptree root;
	boost::property_tree::read_json(filename, root);
	for (auto const &key_and_value : root)
	{
		PostProcessingStage *stage = createPostProcessingStage(key_and_value.first.c_str());
		if (stage)
		{
			LOG(1, "Reading post processing stage \"" << key_and_value.first << "\"");
			stage->Read(key_and_value.second);
			stages_.push_back(StagePtr(stage));
		}
		else
			LOG(1, "No post processing stage found for \"" << key_and_value.first << "\"");
	}
}

PostProcessingStage *PostProcessor::createPostProcessingStage(char const *name)
{
	auto it = GetPostProcessingStages().find(std::string(name));
	return it != GetPostProcessingStages().end() ? (*it->second)(app_) : nullptr;
}

void PostProcessor::SetCallback(PostProcessorCallback callback)
{
	callback_ = callback;
}

void PostProcessor::AdjustConfig(std::string const &use_case, StreamConfiguration *config)
{
	for (auto &stage : stages_)
	{
		stage->AdjustConfig(use_case, config);
	}
}

void PostProcessor::Configure()
{
	for (auto &stage : stages_)
	{
		stage->Configure();
	}
}

void PostProcessor::Start()
{
	quit_ = false;
	output_thread_ = std::thread(&PostProcessor::outputThread, this);
	workers_quit_ = false;
	if (!stages_.empty())
		for (int i = 0; i < kWorkers; i++)
			workers_.emplace_back(&PostProcessor::workerThread, this);

	for (auto &stage : stages_)
	{
		stage->Start();
	}
}

void PostProcessor::Process(CompletedRequestPtr &request)
{
	if (stages_.empty())
	{
		callback_(request);
		return;
	}

	std::unique_lock<std::mutex> l(mutex_);
	requests_.push(std::move(request)); // caller has given us ownership of this reference

	std::promise<bool> promise;

	// Queue the futures to ensure we have correct ordering in the output thread. The promise/future return value
	// tells us when all the streams for this request have been processed and output_ready_callback_ can be called.
	// (A reference to a std::queue element stays valid until that element is popped.)
	futures_.push(promise.get_future());
	{
		std::lock_guard<std::mutex> jl(jobs_mutex_);
		jobs_.push(Job { &requests_.back(), std::move(promise) });
	}
	jobs_cv_.notify_one();
}

void PostProcessor::workerThread()
{
	while (true)
	{
		Job job;
		{
			std::unique_lock<std::mutex> jl(jobs_mutex_);
			jobs_cv_.wait(jl, [this] { return workers_quit_ || !jobs_.empty(); });
			if (jobs_.empty())
				return;
			job = std::move(jobs_.front());
			jobs_.pop();
		}

		bool drop_request = false;
		for (auto &stage : stages_)
		{
			if (stage->Process(*job.request))
			{
				drop_request = true;
				break;
			}
		}
		job.promise.set_value(drop_request);
		{
			// under the lock, so the output thread can't miss the wake-up
			std::lock_guard<std::mutex> l(mutex_);
		}
		cv_.notify_one();
	}
}

void PostProcessor::outputThread()
{
	while (true)
	{
		CompletedRequestPtr request;

		bool drop_request = false;
		{
			std::unique_lock<std::mutex> l(mutex_);

			cv_.wait(l, [this] {
				return (quit_ && futures_.empty()) ||
					   (!futures_.empty() && futures_.front().wait_for(0s) == std::future_status::ready);
			});

			// Only quit when the futures_ queue is empty.
			if (quit_ && futures_.empty())
				break;

			drop_request = futures_.front().get();
			futures_.pop();
			request = std::move(requests_.front()); // reuse as it's being dropped from the queue
			requests_.pop();
		}

		if (!drop_request)
			callback_(request); // callback can take over ownership from us
	}
}

void PostProcessor::Stop()
{
	for (auto &stage : stages_)
	{
		stage->Stop();
	}

	{
		std::unique_lock<std::mutex> l(mutex_);
		quit_ = true;
		cv_.notify_one();
	}

	output_thread_.join();

	{
		std::lock_guard<std::mutex> jl(jobs_mutex_);
		workers_quit_ = true;
	}
	jobs_cv_.notify_all();
	for (auto &t : workers_)
		t.join();
	workers_.clear();
}

void PostProcessor::Teardown()
{
	for (auto &stage : stages_)
	{
		stage->Teardown();
	}
}
