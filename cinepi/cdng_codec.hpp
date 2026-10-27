/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * cdng_codec.hpp - compressed CinemaDNG tile coding.
 *
 * Two tile codecs, both stored under DNG Compression = 7 as one JPEG stream
 * per tile:
 *
 *   Lossless  SOF3, two components (the tile's even and odd columns), left
 *             predictor. What Adobe's DNG SDK writes and every DNG reader
 *             (Resolve, Adobe, LibRaw) decodes. Bit-exact.
 *
 *   Lossy     SOF1 12-bit DCT, two components on Blackmagic's 2013 BMPCC
 *             split-row layout, coded through a GP-Log2 curve whose inverse
 *             the file carries as its LinearizationTable. Resolve reads it;
 *             readers that expect lossless JPEG under code 7 do not.
 *
 * The layout and curve follow the OpenCine "CinemaDNG: lossless and lossy"
 * specification; the code here is our own.
 *
 * Input is always unpacked Bayer, one uint16 per sample, MSB-justified (what
 * the Pi 5 CFE delivers for every mode cinepi-raw records).
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace cdng
{

/* Tile grid: the fewest tiles of at most 960x720 that cover the frame,
 * sized evenly on 16-sample steps (4K: an exact 4x3 of 960x720; 3840x1600:
 * 4x3 of 960x544). Edge tiles past the frame are padded by
 * repeating the last valid column and row; ImageWidth/Length keep the true
 * size so readers discard the padding. */
struct TileGrid
{
	uint32_t tw, th, across, down;
	uint32_t count() const { return across * down; }
};
TileGrid tileGrid(uint32_t width, uint32_t height);

struct Source
{
	const uint8_t *data;   /* first row */
	uint32_t stride;       /* bytes per row */
	uint32_t width, height;
};

/* Where the tiles landed: offsets relative to the start of the output. */
struct Tiles
{
	std::vector<uint32_t> offsets;
	std::vector<uint32_t> bytes;
	size_t total = 0;
};

/*
 * Huffman tables carried from one frame to the next, as the spec does: a
 * frame that builds tables codes in two passes (statistics, then output);
 * a frame that reuses them codes in one. Carried tables are seeded so they
 * can code any symbol. Opaque; share between threads read-only.
 */
struct HuffTables;
using HuffTablesPtr = std::shared_ptr<const HuffTables>;

/* Lossless. bits = stored precision (8..16); a sample is u16 >> (16 - bits).
 * use: tables from an earlier frame of the same geometry, or nullptr for
 * this frame's own. build: when use is nullptr, receives this frame's
 * tables for later frames.
 * Returns false if [out, out_end) is too small; nothing useful is in it then. */
bool encodeLossless(const Source &src, unsigned bits, uint8_t *out, uint8_t *out_end, Tiles &tiles,
					const HuffTables *use = nullptr, HuffTablesPtr *build = nullptr);

/*
 * GP-Log2 transfer for the lossy rungs.
 *
 *   F(u) = ln(1 + K u) / ln(1 + K)            u = linear fraction of white
 *
 * The curve continues linearly below black for kBelowBlack codes so the
 * negative half of the read noise survives (clipping it lifts and blotches
 * the deepest shadows). The LinearizationTable maps codes onto P..65535 and
 * the file's BlackLevel is P.
 */
struct LogCurve
{
	double K = 0;
	uint16_t fwd[4096];   /* 12-bit input code -> 12-bit log code */
	uint16_t inv[4096];   /* log code -> 16-bit linear (LinearizationTable) */
	uint16_t pedestal;    /* P: BlackLevel to write */
};

/* The highest pixel rate (width x height x fps, Mpx/s) a lossy ratio keeps
 * up with; above it a take is recorded lossless (DngEncoder::setup_encoder).
 * Lossy costs more CPU than lossless, the lower ratios most. Measured on the
 * PR-585R 2026-10-27 (full cinemate, blocks built straight from the frame),
 * with Redis lossy_fallback=0 to record lossy above the limit: 7:1 clean at
 * 4K 50 (415) and scope 72 (442); 5:1 clean at 4K 48 (398) and scope 60;
 * 3:1 clean at 4K 44 (365), lost 4-9% at scope 60 (369) and 4K 48 (398).
 * cinepi-raw publishes these to Redis ("lossy_max_mpx") for cinemate. */
inline double lossyMaxMpx(int ratio)
{
	return ratio == 7 ? 420.0 : ratio == 5 ? 400.0 : 360.0;
}

/* K for a frame: ISO 100 -> 30, 200 -> 9.49, 400 -> 3, 800 -> 1 (clamped
 * outside); ClearHDR always 30. */
double gpLogK(double iso, bool clearHdr);

/* linear[i] is the linear value of 12-bit input code i (nullptr: i itself);
 * black and white are on the same scale. */
void buildLogCurve(LogCurve &curve, double K, const uint16_t *linear, double black, double white);

/* Lossy. src samples are indexed as u16 >> 4 into curve.fwd; scale is the
 * integer percentage applied to the base quantisation table. Carried tables
 * (use/build, as for lossless) were built at some scale; rebuild them when
 * the scale has moved a long way, or the codes get long. */
bool encodeLossy(const Source &src, const LogCurve &curve, int scale, uint8_t *out, uint8_t *out_end,
				 Tiles &tiles, const HuffTables *use = nullptr, HuffTablesPtr *build = nullptr);

} // namespace cdng
