/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * preview_frame_bridge.hpp - event-loop hook into the previewFrame stage.
 *
 * Blends the CineMate-supplied RGBA overlay onto the lores frame that is
 * about to be displayed. Must be called AFTER EncodeBuffer() — the DNG
 * encoder snapshots its thumbnail synchronously in there — and just before
 * ShowPreview(). No-op when the previewFrame stage is not configured or the
 * overlay is disabled/empty.
 */

#pragma once

#include "core/completed_request.hpp"

void previewFrameBlendDisplay(CompletedRequestPtr &completed_request);
