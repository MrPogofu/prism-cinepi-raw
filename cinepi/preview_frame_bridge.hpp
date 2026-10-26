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

/*
 * Preview rate cap. The display, the overlay blend and the shared-memory
 * export all skip frames that are not due, so at high sensor rates the
 * preview path stops costing CPU on every frame. Frames are taken every Nth
 * (by request sequence), never by a wall-clock deadline, so the cadence stays
 * even: at 43 fps with a 30 fps cap the preview shows every 2nd frame.
 * Recording is not affected.
 */
void previewSetRate(double sensor_fps, double max_fps);
bool previewFrameDue(CompletedRequestPtr const &completed_request);
