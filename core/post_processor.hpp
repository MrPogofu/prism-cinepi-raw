/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2021, Raspberry Pi (Trading) Limited
 *
 * post_processor.hpp - Post processor definition.
 */

#pragma once

#include <chrono>
#include <condition_variable>
#include <future>
#include <mutex>
#include <queue>

#include "core/completed_request.hpp"
#include "core/logging.hpp"

namespace libcamera
{
struct StreamConfiguration;
}

class RPiCamApp;

using namespace std::chrono_literals;
class PostProcessingStage;
using PostProcessorCallback = std::function<void(CompletedRequestPtr &)>;
using StreamConfiguration = libcamera::StreamConfiguration;
typedef std::unique_ptr<PostProcessingStage> StagePtr;

class PostProcessor
{
public:
	PostProcessor(RPiCamApp *app);

	~PostProcessor();

	void Read(std::string const &filename);

	void SetCallback(PostProcessorCallback callback);

	void AdjustConfig(std::string const &use_case, StreamConfiguration *config);

	void Configure();

	void Start();

	void Process(CompletedRequestPtr &request);

	void Stop();

	void Teardown();

private:
	PostProcessingStage *createPostProcessingStage(char const *name);

	RPiCamApp *app_;
	std::vector<StagePtr> stages_;
	void outputThread();

	std::queue<CompletedRequestPtr> requests_;
	std::queue<std::future<bool>> futures_;
	std::thread output_thread_;
	bool quit_;
	PostProcessorCallback callback_;
	std::mutex mutex_;
	std::condition_variable cv_;

	/* Persistent workers that run the stages. Upstream started a thread per
	 * frame, a clone and a fresh stack up to 90 times a second; two workers
	 * keep the same overlap between frames. The futures queue still puts
	 * the output in frame order. */
	static constexpr int kWorkers = 2;
	void workerThread();
	struct Job
	{
		CompletedRequestPtr *request;
		std::promise<bool> promise;
	};
	std::vector<std::thread> workers_;
	std::queue<Job> jobs_;
	std::mutex jobs_mutex_;
	std::condition_variable jobs_cv_;
	bool workers_quit_ = false;
};
