/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * cdng_codec.cpp - compressed CinemaDNG tile coding. See cdng_codec.hpp.
 */

#include "cdng_codec.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace cdng
{

namespace
{

/* ── byte and bit output ─────────────────────────────────────────── */

/* Marker segments: plain bytes, no stuffing. */
struct ByteOut
{
	uint8_t *p, *end;
	bool overflow = false;

	void u8(uint8_t v)
	{
		if (p >= end) { overflow = true; return; }
		*p++ = v;
	}
	void u16(uint16_t v) { u8(v >> 8); u8(v & 0xFF); }
};

/* Entropy-coded data: MSB first, a 0x00 stuffed after every 0xFF. Bits
 * leave in 32-bit words; only a word containing 0xFF goes byte by byte. */
class BitWriter
{
public:
	/* the ByteOut must not be written directly until flush() */
	explicit BitWriter(ByteOut &out) : out_(out) {}

	/* n <= 32; bits must already be masked to n bits */
	inline void put(uint32_t bits, int n)
	{
		acc_ = (acc_ << n) | bits;
		nbits_ += n;
		if (nbits_ >= 32)
			flush32();
	}

	/* pad the last byte with 1 bits, as T.81 requires */
	void flush()
	{
		const int pad = (8 - (nbits_ & 7)) & 7;
		if (pad)
			put((1u << pad) - 1u, pad);
		while (nbits_ >= 8)
		{
			nbits_ -= 8;
			byte(static_cast<uint8_t>(acc_ >> nbits_));
		}
		out_.p = p_;
	}

private:
	inline void byte(uint8_t b)
	{
		if (p_ + 2 > out_.end) { out_.overflow = true; return; }
		*p_++ = b;
		if (b == 0xFF)
			*p_++ = 0x00;
	}

	inline void flush32()
	{
		nbits_ -= 32;
		const uint32_t w = static_cast<uint32_t>(acc_ >> nbits_);
		const uint32_t inv = ~w;   /* a 0xFF byte in w is a zero byte here */
		if (((inv - 0x01010101u) & ~inv & 0x80808080u) == 0 && p_ + 4 <= out_.end)
		{
			p_[0] = static_cast<uint8_t>(w >> 24);
			p_[1] = static_cast<uint8_t>(w >> 16);
			p_[2] = static_cast<uint8_t>(w >> 8);
			p_[3] = static_cast<uint8_t>(w);
			p_ += 4;
		}
		else
		{
			byte(static_cast<uint8_t>(w >> 24));
			byte(static_cast<uint8_t>(w >> 16));
			byte(static_cast<uint8_t>(w >> 8));
			byte(static_cast<uint8_t>(w));
		}
	}

	ByteOut &out_;
	uint8_t *p_ = out_.p;
	uint64_t acc_ = 0;
	int nbits_ = 0;
};

inline int nbits(uint32_t a)
{
	return a ? 32 - __builtin_clz(a) : 0;
}

/* ── Huffman tables (T.81 Annex K.2) ─────────────────────────────── */

struct Huff
{
	uint8_t bits[17] = {};    /* bits[l] = number of codes of length l */
	uint8_t val[256] = {};
	int nval = 0;
	uint16_t code[256] = {};
	uint8_t size[256] = {};
};

/* Optimal length-limited table from symbol frequencies, the way libjpeg's
 * jpeg_gen_optimal_table() does it: a reserved symbol 256 keeps any code
 * from being all ones, lengths over 16 are folded back, then the reserved
 * code is dropped from the longest length. */
void buildHuff(const uint32_t *freqIn, Huff &h)
{
	long freq[257];
	int codesize[257] = {};
	int others[257];
	for (int i = 0; i < 256; i++)
		freq[i] = freqIn[i];
	freq[256] = 1;
	std::fill(std::begin(others), std::end(others), -1);

	for (;;)
	{
		int c1 = -1, c2 = -1;
		long v = 1000000000L;
		for (int i = 0; i <= 256; i++)
			if (freq[i] && freq[i] <= v) { v = freq[i]; c1 = i; }
		v = 1000000000L;
		for (int i = 0; i <= 256; i++)
			if (freq[i] && freq[i] <= v && i != c1) { v = freq[i]; c2 = i; }
		if (c2 < 0)
			break;

		freq[c1] += freq[c2];
		freq[c2] = 0;
		codesize[c1]++;
		while (others[c1] >= 0) { c1 = others[c1]; codesize[c1]++; }
		others[c1] = c2;
		codesize[c2]++;
		while (others[c2] >= 0) { c2 = others[c2]; codesize[c2]++; }
	}

	int bits[33] = {};
	for (int i = 0; i <= 256; i++)
		if (codesize[i])
			bits[codesize[i]]++;

	for (int i = 32; i > 16; i--)
		while (bits[i] > 0)
		{
			int j = i - 2;
			while (bits[j] == 0)
				j--;
			bits[i] -= 2;
			bits[i - 1]++;
			bits[j + 1] += 2;
			bits[j]--;
		}
	int i = 16;
	while (bits[i] == 0)
		i--;
	bits[i]--;

	h = Huff{};
	for (int l = 1; l <= 16; l++)
		h.bits[l] = static_cast<uint8_t>(bits[l]);
	for (int l = 1; l <= 32; l++)
		for (int s = 0; s < 256; s++)
			if (codesize[s] == l)
				h.val[h.nval++] = static_cast<uint8_t>(s);

	/* canonical codes (T.81 Annex C) */
	uint16_t code = 0;
	int k = 0;
	for (int l = 1; l <= 16; l++)
	{
		for (int n = 0; n < h.bits[l]; n++, k++)
		{
			h.code[h.val[k]] = code++;
			h.size[h.val[k]] = static_cast<uint8_t>(l);
		}
		code <<= 1;
	}
}

void writeDHT(ByteOut &o, uint8_t tcth, const Huff &h)
{
	o.u8(0xFF); o.u8(0xC4);
	o.u16(static_cast<uint16_t>(2 + 1 + 16 + h.nval));
	o.u8(tcth);
	for (int l = 1; l <= 16; l++)
		o.u8(h.bits[l]);
	for (int k = 0; k < h.nval; k++)
		o.u8(h.val[k]);
}

/* one Bayer row of a tile, column-padded by repeating the last valid sample */
inline void loadRow(const Source &s, uint32_t x0, uint32_t y, uint32_t tw, uint32_t vw, uint16_t *dst)
{
	const uint16_t *src = reinterpret_cast<const uint16_t *>(s.data + static_cast<size_t>(y) * s.stride) + x0;
	std::memcpy(dst, src, vw * sizeof(uint16_t));
	for (uint32_t x = vw; x < tw; x++)
		dst[x] = dst[vw - 1];
}

/* ── lossless tile ───────────────────────────────────────────────── */

/* Huffman codes with each category's magnitude-bit count folded in, so a
 * sample goes out in one put() without branching. */
struct LosslessCodes
{
	uint32_t code[2][17];
	uint8_t len[2][17];
	uint8_t extra[17];

	explicit LosslessCodes(const Huff *h)
	{
		for (int k = 0; k <= 16; k++)
			extra[k] = static_cast<uint8_t>(k == 16 ? 0 : k);   /* category 16 has no extra bits */
		for (int c = 0; c < 2; c++)
			for (int k = 0; k <= 16; k++)
			{
				code[c][k] = static_cast<uint32_t>(h[c].code[k]) << extra[k];
				len[c][k] = static_cast<uint8_t>(h[c].size[k] + extra[k]);
			}
	}
};

/* T.81 predictor 1 per component. Component 0 is the tile's even columns,
 * component 1 the odd ones, so a sample's left neighbour is two columns
 * back; the first pair predicts from the row above (or 2^(P-1) on row 0). */
inline void predictRow(const uint16_t *cur, const uint16_t *prev, bool first, unsigned bits, uint32_t tw,
					   int16_t *d)
{
	const int p0 = first ? 1 << (bits - 1) : prev[0];
	const int p1 = first ? 1 << (bits - 1) : prev[1];
	d[0] = static_cast<int16_t>(cur[0] - p0);
	d[1] = static_cast<int16_t>(cur[1] - p1);
	for (uint32_t x = 2; x < tw; x++)
		d[x] = static_cast<int16_t>(cur[x] - cur[x - 2]);
}

/* predictRow straight from the frame's rows, the shift down to the sample
 * depth folded in: no copy of the row first. Only for a tile that lies
 * wholly inside the frame's width. */
inline void predictFrameRow(const uint16_t *cur, const uint16_t *prev, bool first, unsigned bits, unsigned shift,
							uint32_t tw, int16_t *d)
{
	const int p0 = first ? 1 << (bits - 1) : prev[0] >> shift;
	const int p1 = first ? 1 << (bits - 1) : prev[1] >> shift;
	d[0] = static_cast<int16_t>((cur[0] >> shift) - p0);
	d[1] = static_cast<int16_t>((cur[1] >> shift) - p1);
	uint32_t x = 2;
#if defined(__aarch64__)
	const int16x8_t sh = vdupq_n_s16(-static_cast<int16_t>(shift));
	for (; x + 8 <= tw; x += 8)
	{
		const uint16x8_t a = vshlq_u16(vld1q_u16(cur + x), sh);
		const uint16x8_t b = vshlq_u16(vld1q_u16(cur + x - 2), sh);
		vst1q_s16(d + x, vreinterpretq_s16_u16(vsubq_u16(a, b)));
	}
#endif
	for (; x < tw; x++)
		d[x] = static_cast<int16_t>((cur[x] >> shift) - (cur[x - 2] >> shift));
}

inline void emitRow(BitWriter &bw, const int16_t *d, uint32_t tw, const LosslessCodes &t)
{
	for (uint32_t x = 0; x < tw; x += 2)
		for (int c = 0; c < 2; c++)
		{
			const int v = d[x + c];
			const int k = nbits(static_cast<uint32_t>(std::abs(v)));
			const int e = t.extra[k];
			const uint32_t mag = static_cast<uint32_t>(v + (v >> 31)) & ((1u << e) - 1u);  /* v, or v-1 if negative */
			bw.put(t.code[c][k] | mag, t.len[c][k]);
		}
}

/* Entropy-coded data like BitWriter, for codes of up to 56 bits: the bits
 * sit at the top of a 64-bit word and every whole byte leaves after each
 * put() in one 8-byte store, so there is no branch on how full the word
 * is. Only bytes that include a 0xFF (rare) go one at a time, for the
 * stuffing. The store writes past the bytes it keeps, so it needs 8 bytes
 * of room; nearer the end it goes byte by byte as well. */
class WideBitWriter
{
public:
	/* the ByteOut must not be written directly until flush() */
	explicit WideBitWriter(ByteOut &out) : out_(out) {}

	/* 1 <= n <= 56; bits must already be masked to n bits */
	inline void put(uint64_t bits, int n)
	{
		acc_ |= bits << (64 - nbits_ - n);
		nbits_ += n;
		const int bytes = nbits_ >> 3;
		const uint64_t inv = ~acc_;   /* a 0xFF byte in acc_ is a zero byte here */
		const uint64_t ff = (inv - 0x0101010101010101ull) & ~inv & 0x8080808080808080ull;
		const uint64_t leaving = ~(~0ull >> (8 * bytes));
		if ((ff & leaving) == 0 && p_ + 8 <= out_.end)
		{
			const uint64_t be = __builtin_bswap64(acc_);
			std::memcpy(p_, &be, 8);
			p_ += bytes;
			acc_ <<= 8 * bytes;
			nbits_ -= 8 * bytes;
		}
		else
			while (nbits_ >= 8)
			{
				byte(static_cast<uint8_t>(acc_ >> 56));
				acc_ <<= 8;
				nbits_ -= 8;
			}
	}

	/* pad the last byte with 1 bits, as T.81 requires */
	void flush()
	{
		const int pad = (8 - (nbits_ & 7)) & 7;
		if (pad)
			put((1u << pad) - 1u, pad);
		out_.p = p_;
	}

private:
	inline void byte(uint8_t b)
	{
		if (p_ + 2 > out_.end) { out_.overflow = true; return; }
		*p_++ = b;
		if (b == 0xFF)
			*p_++ = 0x00;
	}

	ByteOut &out_;
	uint8_t *p_ = out_.p;
	uint64_t acc_ = 0;   /* nbits_ valid bits at the top; nbits_ <= 7 between puts */
	int nbits_ = 0;
};

/* Code and length of every difference a sample of 12 bits or fewer can
 * produce, per component: one lookup per sample instead of abs, clz and the
 * magnitude mask. 80 KB, so it lives per thread, and is refilled only when
 * a tile's tables differ from the last tile's (carried tables mostly
 * don't). */
struct LosslessLut
{
	static constexpr int kRange = 4096;   /* differences are -4095..4095 */
	uint32_t code[2][2 * kRange];
	uint8_t len[2][2 * kRange];
	uint32_t forCode[2][17];
	uint8_t forLen[2][17];
	bool filled = false;

	void fill(const LosslessCodes &t)
	{
		if (filled && !std::memcmp(forCode, t.code, sizeof(forCode)) && !std::memcmp(forLen, t.len, sizeof(forLen)))
			return;
		for (int c = 0; c < 2; c++)
			for (int v = 1 - kRange; v < kRange; v++)
			{
				const int k = nbits(static_cast<uint32_t>(std::abs(v)));
				const int e = t.extra[k];
				const uint32_t mag = static_cast<uint32_t>(v + (v >> 31)) & ((1u << e) - 1u);
				code[c][v + kRange] = t.code[c][k] | mag;
				len[c][v + kRange] = t.len[c][k];
			}
		std::memcpy(forCode, t.code, sizeof(forCode));
		std::memcpy(forLen, t.len, sizeof(forLen));
		filled = true;
	}
};

/* emitRow for <= 12-bit samples: four samples go out in one put() when
 * their codes fit in 56 bits, which they nearly always do. A sample's code
 * is at most 28 bits, so a pair always fits. */
inline void emitRowLut(WideBitWriter &bw, const int16_t *d, uint32_t tw, const LosslessLut &t)
{
	const uint32_t *c0 = t.code[0] + LosslessLut::kRange, *c1 = t.code[1] + LosslessLut::kRange;
	const uint8_t *l0 = t.len[0] + LosslessLut::kRange, *l1 = t.len[1] + LosslessLut::kRange;
	uint32_t x = 0;
	for (; x + 4 <= tw; x += 4)
	{
		const int a = d[x], b = d[x + 1], c = d[x + 2], e = d[x + 3];
		const int lb = l1[b], le = l1[e];
		const int lp = l0[a] + lb, lq = l0[c] + le;
		const uint64_t p = (static_cast<uint64_t>(c0[a]) << lb) | c1[b];
		const uint64_t q = (static_cast<uint64_t>(c0[c]) << le) | c1[e];
		if (lp + lq <= 56)
			bw.put((p << lq) | q, lp + lq);
		else
		{
			bw.put(p, lp);
			bw.put(q, lq);
		}
	}
	for (; x < tw; x += 2)
		bw.put((static_cast<uint64_t>(c0[d[x]]) << l1[d[x + 1]]) | c1[d[x + 1]], l0[d[x]] + l1[d[x + 1]]);
}

/* use: carried tables (one pass); otherwise the tile's own statistics pick
 * the tables (two passes) and, if build is given, they are also returned
 * for later frames. Every category is seeded, so carried tables can code
 * anything a later frame throws at them. */
void losslessTile(const Source &s, unsigned bits, uint32_t x0, uint32_t y0, uint32_t tw, uint32_t th, ByteOut &o,
				  const Huff *use, Huff *build)
{
	/* thread_local with a constructor costs a TLS wrapper call per use;
	 * bind plain references once per tile */
	thread_local std::vector<int16_t> diffTls;
	thread_local std::vector<uint16_t> rowATls, rowBTls, rowDiffTls;
	std::vector<int16_t> &diff = diffTls;
	std::vector<uint16_t> &rowA = rowATls, &rowB = rowBTls;
	rowA.resize(tw);
	rowB.resize(tw);

	const unsigned shift = 16 - bits;
	const uint32_t vw = std::min(tw, s.width - x0);
	const uint32_t vh = std::min(th, s.height - y0);
	/* The difference row of tile row y; rows below the frame repeat its
	 * last row. A tile wholly inside the frame's width predicts from the
	 * frame itself; one that sticks out past it is copied and padded. */
	const bool inside = vw == tw;
	uint16_t *cur = rowA.data(), *prev = rowB.data();
	auto frameRow = [&](uint32_t y)
	{
		return reinterpret_cast<const uint16_t *>(s.data + static_cast<size_t>(y0 + std::min(y, vh - 1)) * s.stride) + x0;
	};
	auto predict = [&](uint32_t y, int16_t *d)
	{
		if (inside)
			predictFrameRow(frameRow(y), y ? frameRow(y - 1) : nullptr, y == 0, bits, shift, tw, d);
		else
		{
			loadRow(s, x0, y0 + std::min(y, vh - 1), tw, vw, cur);
			if (shift)
				for (uint32_t x = 0; x < tw; x++)
					cur[x] >>= shift;
			predictRow(cur, prev, y == 0, bits, tw, d);
			std::swap(cur, prev);
		}
	};

	Huff own[2];
	const Huff *h = use;
	if (!use)
	{
		diff.resize(static_cast<size_t>(tw) * th);
		uint32_t freq[2][256] = {};
		for (int c = 0; c < 2; c++)
			for (int k = 0; k <= 16; k++)
				freq[c][k] = 1;

		for (uint32_t y = 0; y < th; y++)
		{
			int16_t *d = diff.data() + static_cast<size_t>(y) * tw;
			predict(y, d);
			for (uint32_t x = 0; x < tw; x += 2)
			{
				freq[0][nbits(std::abs(static_cast<int>(d[x])))]++;
				freq[1][nbits(std::abs(static_cast<int>(d[x + 1])))]++;
			}
		}
		buildHuff(freq[0], own[0]);
		buildHuff(freq[1], own[1]);
		if (build)
		{
			build[0] = own[0];
			build[1] = own[1];
		}
		h = own;
	}

	/* headers */
	o.u8(0xFF); o.u8(0xD8);                                     /* SOI */
	o.u8(0xFF); o.u8(0xC3); o.u16(14);                          /* SOF3 */
	o.u8(static_cast<uint8_t>(bits));
	o.u16(static_cast<uint16_t>(th));
	o.u16(static_cast<uint16_t>(tw / 2));
	o.u8(2);
	o.u8(1); o.u8(0x11); o.u8(0);
	o.u8(2); o.u8(0x11); o.u8(0);
	writeDHT(o, 0x00, h[0]);
	writeDHT(o, 0x01, h[1]);
	o.u8(0xFF); o.u8(0xDA); o.u16(10);                          /* SOS */
	o.u8(2);
	o.u8(1); o.u8(0x00);
	o.u8(2); o.u8(0x10);
	o.u8(1); o.u8(0); o.u8(0);                                  /* Ss=1 (predictor), Se, AhAl */

	const LosslessCodes codes(h);
	/* one pass with carried tables: predict a row and code it straight
	 * away; otherwise code the differences the first pass kept */
	std::vector<uint16_t> &rowDiffU = rowDiffTls;
	rowDiffU.resize(tw);
	int16_t *rowDiff = reinterpret_cast<int16_t *>(rowDiffU.data());
	auto rowAt = [&](uint32_t y) -> const int16_t *
	{
		if (!use)
			return diff.data() + static_cast<size_t>(y) * tw;
		predict(y, rowDiff);
		return rowDiff;
	};
	if (bits <= 12)
	{
		thread_local LosslessLut lutTls;
		LosslessLut &lut = lutTls;
		lut.fill(codes);
		WideBitWriter bw(o);
		for (uint32_t y = 0; y < th && !o.overflow; y++)
			emitRowLut(bw, rowAt(y), tw, lut);
		bw.flush();
	}
	else
	{
		BitWriter bw(o);
		for (uint32_t y = 0; y < th && !o.overflow; y++)
			emitRow(bw, rowAt(y), tw, codes);
		bw.flush();
	}
	o.u8(0xFF); o.u8(0xD9);                                     /* EOI */
}

/* ── lossy tile ──────────────────────────────────────────────────── */

const int kNatural[64] = {
	0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,
	12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6,  7,  14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

/* The 2013 BMPCC CFA table with its high-frequency ramp square-rooted and
 * a DC step of 3 (a coarse DC step lets the four colours of a 16x16 area
 * disagree, which tints the block). Natural (row-major) order. */
const uint16_t kBaseQ[64] = {
	3,  6,  6,  7,  8,  10, 11, 13,
	6,  7,  6,  7,  8,  9,  10, 11,
	6,  6,  8,  8,  9,  10, 11, 12,
	7,  7,  8,  9,  10, 11, 12, 13,
	8,  8,  9,  10, 12, 13, 14, 15,
	10, 9,  10, 11, 13, 14, 15, 17,
	11, 10, 11, 12, 14, 15, 17, 19,
	13, 11, 12, 13, 15, 17, 19, 19,
};

const float kAanScale[8] = {
	1.0f, 1.387039845f, 1.306562965f, 1.175875602f,
	1.0f, 0.785694958f, 0.541196100f, 0.275899379f,
};

/* One AAN pass (libjpeg jfdctflt) down the columns of an 8x8 block: every
 * statement works on a whole row of 8 lanes, so the compiler turns it into
 * NEON. Running it, transposing, and running it again gives the 2-D DCT
 * transposed: out[u][v] holds coefficient (v, u), times
 * 8 * kAanScale[u] * kAanScale[v]; the quantiser folds that back out. */
inline void aanColumns(float (&r)[8][8])
{
	for (int j = 0; j < 8; j++)
	{
		const float tmp0 = r[0][j] + r[7][j], tmp7 = r[0][j] - r[7][j];
		const float tmp1 = r[1][j] + r[6][j], tmp6 = r[1][j] - r[6][j];
		const float tmp2 = r[2][j] + r[5][j], tmp5 = r[2][j] - r[5][j];
		const float tmp3 = r[3][j] + r[4][j], tmp4 = r[3][j] - r[4][j];

		const float tmp10 = tmp0 + tmp3, tmp13 = tmp0 - tmp3;
		const float tmp11 = tmp1 + tmp2, tmp12 = tmp1 - tmp2;
		r[0][j] = tmp10 + tmp11;
		r[4][j] = tmp10 - tmp11;
		const float z1 = (tmp12 + tmp13) * 0.707106781f;
		r[2][j] = tmp13 + z1;
		r[6][j] = tmp13 - z1;

		const float o10 = tmp4 + tmp5, o11 = tmp5 + tmp6, o12 = tmp6 + tmp7;
		const float z5 = (o10 - o12) * 0.382683433f;
		const float z2 = 0.541196100f * o10 + z5;
		const float z4 = 1.306562965f * o12 + z5;
		const float z3 = o11 * 0.707106781f;
		const float z11 = tmp7 + z3, z13 = tmp7 - z3;
		r[5][j] = z13 + z2;
		r[3][j] = z13 - z2;
		r[1][j] = z11 + z4;
		r[7][j] = z11 - z4;
	}
}

#if defined(__aarch64__)
inline void transpose4(float32x4_t &a, float32x4_t &b, float32x4_t &c, float32x4_t &d)
{
	const float32x4_t t0 = vtrn1q_f32(a, b), t1 = vtrn2q_f32(a, b);
	const float32x4_t t2 = vtrn1q_f32(c, d), t3 = vtrn2q_f32(c, d);
	a = vreinterpretq_f32_f64(vtrn1q_f64(vreinterpretq_f64_f32(t0), vreinterpretq_f64_f32(t2)));
	b = vreinterpretq_f32_f64(vtrn1q_f64(vreinterpretq_f64_f32(t1), vreinterpretq_f64_f32(t3)));
	c = vreinterpretq_f32_f64(vtrn2q_f64(vreinterpretq_f64_f32(t0), vreinterpretq_f64_f32(t2)));
	d = vreinterpretq_f32_f64(vtrn2q_f64(vreinterpretq_f64_f32(t1), vreinterpretq_f64_f32(t3)));
}

/* in registers: four 4x4 transposes, the off-diagonal pair swapped */
inline void transpose8(float (&r)[8][8])
{
	float32x4_t lo[8], hi[8];
	for (int i = 0; i < 8; i++)
	{
		lo[i] = vld1q_f32(&r[i][0]);
		hi[i] = vld1q_f32(&r[i][4]);
	}
	transpose4(lo[0], lo[1], lo[2], lo[3]);
	transpose4(hi[0], hi[1], hi[2], hi[3]);
	transpose4(lo[4], lo[5], lo[6], lo[7]);
	transpose4(hi[4], hi[5], hi[6], hi[7]);
	for (int i = 0; i < 4; i++)
	{
		vst1q_f32(&r[i][0], lo[i]);
		vst1q_f32(&r[i][4], lo[4 + i]);
		vst1q_f32(&r[4 + i][0], hi[i]);
		vst1q_f32(&r[4 + i][4], hi[4 + i]);
	}
}

/* Zigzag order for the DCT's transposed output: zz[k] = q[t[k]]. On NEON the
 * 64 coefficients are split into low and high bytes, each half put in
 * zigzag order by one 64-byte table lookup per 16, and zipped back. */
struct ZigZag
{
	int t[64];
	uint8x16x4_t idx;
	void init(const int *order)
	{
		uint8_t b[64];
		for (int k = 0; k < 64; k++)
		{
			t[k] = order[k];
			b[k] = static_cast<uint8_t>(order[k]);
		}
		for (int i = 0; i < 4; i++)
			idx.val[i] = vld1q_u8(b + 16 * i);
	}
	inline void gather(const int16_t *q, int16_t *zz) const
	{
		uint8x16x4_t lo, hi;
		for (int i = 0; i < 4; i++)
		{
			const uint8x16_t a = vld1q_u8(reinterpret_cast<const uint8_t *>(q + 16 * i));
			const uint8x16_t b = vld1q_u8(reinterpret_cast<const uint8_t *>(q + 16 * i + 8));
			lo.val[i] = vuzp1q_u8(a, b);
			hi.val[i] = vuzp2q_u8(a, b);
		}
		for (int i = 0; i < 4; i++)
		{
			const uint8x16_t l = vqtbl4q_u8(lo, idx.val[i]);
			const uint8x16_t h = vqtbl4q_u8(hi, idx.val[i]);
			vst1q_u8(reinterpret_cast<uint8_t *>(zz + 16 * i), vzip1q_u8(l, h));
			vst1q_u8(reinterpret_cast<uint8_t *>(zz + 16 * i + 8), vzip2q_u8(l, h));
		}
	}
};

/* bit f set for every nonzero q[f]: one byte flag per coefficient, each
 * weighted by its bit, then three rounds of pairwise adds pack the 64 flags
 * into 8 bytes (a per-row horizontal add was the slow part) */
inline uint64_t nonzeroBits(const int16_t *q)
{
	static const uint8_t kWeights[16] = { 1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128 };
	const uint8x16_t w = vld1q_u8(kWeights);
	uint8x16_t f[4];
	for (int i = 0; i < 4; i++)
	{
		const int16x8_t a = vld1q_s16(q + 16 * i), b = vld1q_s16(q + 16 * i + 8);
		f[i] = vandq_u8(vcombine_u8(vmovn_u16(vtstq_s16(a, a)), vmovn_u16(vtstq_s16(b, b))), w);
	}
	const uint8x16_t p0 = vpaddq_u8(f[0], f[1]), p1 = vpaddq_u8(f[2], f[3]);
	const uint8x16_t p2 = vpaddq_u8(p0, p1);
	const uint8x16_t p3 = vpaddq_u8(p2, p2);
	return vgetq_lane_u64(vreinterpretq_u64_u8(p3), 0);
}
#else
inline void transpose8(float (&r)[8][8])
{
	for (int i = 0; i < 8; i++)
		for (int j = i + 1; j < 8; j++)
			std::swap(r[i][j], r[j][i]);
}

inline uint64_t nonzeroBits(const int16_t *q)
{
	uint64_t m = 0;
	for (int f = 0; f < 64; f++)
		m |= static_cast<uint64_t>(q[f] != 0) << f;
	return m;
}

struct ZigZag
{
	int t[64];
	void init(const int *order) { std::copy(order, order + 64, t); }
	inline void gather(const int16_t *q, int16_t *zz) const
	{
		for (int k = 0; k < 64; k++)
			zz[k] = q[t[k]];
	}
};
#endif

#if defined(__aarch64__)
/* aanColumns on a block held in registers: r[i] is row i, four columns per
 * vector (lo: 0-3, hi: 4-7). The same float operations in the same order as
 * the scalar pass (multiplies and adds kept separate, as -std=c++17 doesn't
 * contract them), so the result is bit-identical. */
inline void aanColumnsV(float32x4_t (&r)[8])
{
	const float32x4_t tmp0 = vaddq_f32(r[0], r[7]), tmp7 = vsubq_f32(r[0], r[7]);
	const float32x4_t tmp1 = vaddq_f32(r[1], r[6]), tmp6 = vsubq_f32(r[1], r[6]);
	const float32x4_t tmp2 = vaddq_f32(r[2], r[5]), tmp5 = vsubq_f32(r[2], r[5]);
	const float32x4_t tmp3 = vaddq_f32(r[3], r[4]), tmp4 = vsubq_f32(r[3], r[4]);

	const float32x4_t tmp10 = vaddq_f32(tmp0, tmp3), tmp13 = vsubq_f32(tmp0, tmp3);
	const float32x4_t tmp11 = vaddq_f32(tmp1, tmp2), tmp12 = vsubq_f32(tmp1, tmp2);
	r[0] = vaddq_f32(tmp10, tmp11);
	r[4] = vsubq_f32(tmp10, tmp11);
	const float32x4_t z1 = vmulq_n_f32(vaddq_f32(tmp12, tmp13), 0.707106781f);
	r[2] = vaddq_f32(tmp13, z1);
	r[6] = vsubq_f32(tmp13, z1);

	const float32x4_t o10 = vaddq_f32(tmp4, tmp5), o11 = vaddq_f32(tmp5, tmp6), o12 = vaddq_f32(tmp6, tmp7);
	const float32x4_t z5 = vmulq_n_f32(vsubq_f32(o10, o12), 0.382683433f);
	const float32x4_t z2 = vaddq_f32(vmulq_n_f32(o10, 0.541196100f), z5);
	const float32x4_t z4 = vaddq_f32(vmulq_n_f32(o12, 1.306562965f), z5);
	const float32x4_t z3 = vmulq_n_f32(o11, 0.707106781f);
	const float32x4_t z11 = vaddq_f32(tmp7, z3), z13 = vsubq_f32(tmp7, z3);
	r[5] = vaddq_f32(z13, z2);
	r[3] = vsubq_f32(z13, z2);
	r[1] = vaddq_f32(z11, z4);
	r[7] = vsubq_f32(z11, z4);
}
#endif

/* DCT, quantise and zigzag one 8x8 block of a component plane. mask gets
 * bit k set for every nonzero zigzag coefficient k. */
inline void dctQuantBlock(const int16_t *src, uint32_t stride, const float *recipT, const ZigZag &zig,
						  int16_t *zz, uint64_t &mask)
{
	alignas(16) int16_t qf[64];
#if defined(__aarch64__)
	/* The whole block stays in registers: the version through a float
	 * array spent ~140 ns a block, a third of all lossy time, mostly on
	 * memory traffic and a scalar int16 -> float load. */
	float32x4_t lo[8], hi[8];
	for (int r = 0; r < 8; r++)
	{
		const int16x8_t v = vld1q_s16(src + r * stride);
		lo[r] = vcvtq_f32_s32(vmovl_s16(vget_low_s16(v)));
		hi[r] = vcvtq_f32_s32(vmovl_s16(vget_high_s16(v)));
	}
	aanColumnsV(lo);
	aanColumnsV(hi);
	/* transpose: rows 0-3 / 4-7 of the left and right halves */
	transpose4(lo[0], lo[1], lo[2], lo[3]);
	transpose4(hi[0], hi[1], hi[2], hi[3]);
	transpose4(lo[4], lo[5], lo[6], lo[7]);
	transpose4(hi[4], hi[5], hi[6], hi[7]);
	float32x4_t a[8], b[8];   /* transposed rows: a = columns 0-3, b = 4-7 */
	for (int i = 0; i < 4; i++)
	{
		a[i] = lo[i];
		b[i] = lo[4 + i];
		a[4 + i] = hi[i];
		b[4 + i] = hi[4 + i];
	}
	aanColumnsV(a);
	aanColumnsV(b);

	/* round half away from zero: v + copysign(0.5, v), truncated; then
	 * clamped (12-bit JPEG: AC size <= 14) */
	const uint32x4_t signBit = vdupq_n_u32(0x80000000u);
	const float32x4_t half = vdupq_n_f32(0.5f);
	const int32x4_t lim = vdupq_n_s32(16383), nlim = vdupq_n_s32(-16383);
	auto quant = [&](float32x4_t x, const float *rc) -> int32x4_t
	{
		const float32x4_t v = vmulq_f32(x, vld1q_f32(rc));
		const float32x4_t h = vbslq_f32(signBit, v, half);
		const int32x4_t q = vcvtq_s32_f32(vaddq_f32(v, h));
		return vmaxq_s32(vminq_s32(q, lim), nlim);
	};
	for (int r = 0; r < 8; r++)
	{
		const int32x4_t q0 = quant(a[r], recipT + 8 * r);
		const int32x4_t q1 = quant(b[r], recipT + 8 * r + 4);
		vst1q_s16(qf + 8 * r, vcombine_s16(vmovn_s32(q0), vmovn_s32(q1)));
	}
#else
	float blk[8][8];
	for (int r = 0; r < 8; r++)
		for (int k = 0; k < 8; k++)
			blk[r][k] = src[r * stride + k];
	aanColumns(blk);
	transpose8(blk);
	aanColumns(blk);

	/* round half away from zero, branch-free so it vectorises */
	const float *flat = &blk[0][0];
	for (int f = 0; f < 64; f++)
	{
		const float v = flat[f] * recipT[f];
		const int q = static_cast<int>(v + std::copysign(0.5f, v));
		qf[f] = static_cast<int16_t>(std::min(std::max(q, -16383), 16383));  /* 12-bit JPEG: AC size <= 14 */
	}
#endif
	zig.gather(qf, zz);
	mask = nonzeroBits(zz);
}

inline void countBlock(const int16_t *zz, uint64_t mask, int &prevDc, uint32_t *dcFreq, uint32_t *acFreq)
{
	dcFreq[nbits(std::abs(zz[0] - prevDc))]++;
	prevDc = zz[0];
	/* walk only the nonzero AC coefficients */
	uint64_t m = mask & ~1ull;
	int last = 0;
	while (m)
	{
		const int k = __builtin_ctzll(m);
		m &= m - 1;
		int run = k - last - 1;
		for (; run > 15; run -= 16)
			acFreq[0xF0]++;
		acFreq[(run << 4) | nbits(std::abs(zz[k]))]++;
		last = k;
	}
	if (last != 63)
		acFreq[0x00]++;
}

/* AC code and length, magnitude bits folded in, for every run 0..15 and
 * value -255..255, which is nearly every coefficient: one lookup instead of
 * abs, clz, the symbol and the magnitude mask. 40 KB, per thread, filled
 * per tile and component. */
struct AcLut
{
	static constexpr int kV = 256;
	uint32_t code[16][2 * kV];
	uint8_t len[16][2 * kV];

	void fill(const Huff &A)
	{
		for (int r = 0; r < 16; r++)
			for (int v = 1 - kV; v < kV; v++)
			{
				const int k = nbits(static_cast<uint32_t>(std::abs(v)));
				const int sym = (r << 4) | k;
				const uint32_t mag = static_cast<uint32_t>(v + (v >> 31)) & ((1u << k) - 1u);
				code[r][v + kV] = (static_cast<uint32_t>(A.code[sym]) << k) | mag;
				len[r][v + kV] = static_cast<uint8_t>(A.size[sym] + k);
			}
	}
};

/* A block's codes are gathered into up to 56 bits before each put(): a
 * symbol is at most 31 bits, and most blocks need one or two puts. */
inline void emitBlock(WideBitWriter &bw, const int16_t *zz, uint64_t mask, int &prevDc, const Huff &D, const Huff &A,
					  const AcLut &L)
{
	uint64_t pend = 0;
	int plen = 0;
	auto add = [&](uint64_t code, int len)
	{
		if (plen + len > 56)
		{
			bw.put(pend, plen);
			pend = 0;
			plen = 0;
		}
		pend = (pend << len) | code;
		plen += len;
	};

	const int diff = zz[0] - prevDc;
	prevDc = zz[0];
	int k = nbits(std::abs(diff));
	const uint32_t dmag = static_cast<uint32_t>(diff + (diff >> 31)) & ((1u << k) - 1u);
	add((static_cast<uint32_t>(D.code[k]) << k) | dmag, D.size[k] + k);

	uint64_t m = mask & ~1ull;
	int last = 0;
	while (m)
	{
		const int i = __builtin_ctzll(m);
		m &= m - 1;
		int run = i - last - 1;
		for (; run > 15; run -= 16)
			add(A.code[0xF0], A.size[0xF0]);
		const int v = zz[i];
		if (static_cast<unsigned>(v + AcLut::kV - 1) < 2u * AcLut::kV - 1)
			add(L.code[run][v + AcLut::kV], L.len[run][v + AcLut::kV]);
		else
		{
			k = nbits(std::abs(v));
			const int sym = (run << 4) | k;
			const uint32_t mag = static_cast<uint32_t>(v + (v >> 31)) & ((1u << k) - 1u);
			add((static_cast<uint32_t>(A.code[sym]) << k) | mag, A.size[sym] + k);
		}
		last = i;
	}
	if (last != 63)
		add(A.code[0x00], A.size[0x00]);
	bw.put(pend, plen);
}

struct LossyHuff
{
	Huff dc[2], ac[2];
};

/* use / build: as losslessTile(). Tables built for carrying are seeded with
 * every DC category and every AC run/size, EOB and ZRL. */
void lossyTile(const Source &s, const LogCurve &curve, const uint16_t *Q, const float *recip, uint32_t x0,
			   uint32_t y0, uint32_t tw, uint32_t th, ByteOut &o, const LossyHuff *use, LossyHuff *build)
{
	const uint32_t hw = tw / 2, h = th / 2;
	const uint32_t bw = tw / 8, bh = h / 8, nblk = bw * bh;
	const uint32_t vw = std::min(tw, s.width - x0);
	const uint32_t vh = std::min(th, s.height - y0);

	/* bound once per tile, see losslessTile() */
	thread_local std::vector<int16_t> planeTls[2];
	thread_local std::vector<int16_t> coefTls[2];
	thread_local std::vector<uint64_t> nzMaskTls[2];   /* bit k: zigzag coefficient k is nonzero */
	thread_local std::vector<uint16_t> rowATls, rowBTls;
	std::vector<int16_t> (&plane)[2] = planeTls;
	std::vector<int16_t> (&coef)[2] = coefTls;
	std::vector<uint64_t> (&nzMask)[2] = nzMaskTls;
	std::vector<uint16_t> &rowA = rowATls, &rowB = rowBTls;
	rowA.resize(tw);
	rowB.resize(tw);
	for (int c = 0; c < 2; c++)
		plane[c].resize(static_cast<size_t>(tw) * h);

	/* Blackmagic's split-row layout: component c holds column parity c; its
	 * left half is the even Bayer rows and its right half the odd ones, so
	 * each component row carries two Bayer rows of one colour pair. */
	/* A tile wholly inside the frame's width builds each 8x8 block straight
	 * from the frame's rows just before its DCT (blockSrc below): a 960x720
	 * tile's two planes (1.4 MB) don't fit a core's L2, so writing them out
	 * and reading them back cost more than the lookups. A tile that sticks
	 * out past the frame is copied, padded and planed as before. */
	const bool inside = vw == tw;
	auto bayerRow = [&](uint32_t y, std::vector<uint16_t> &copy) -> const uint16_t *
	{
		loadRow(s, x0, y0 + std::min(y, vh - 1), tw, vw, copy.data());
		return copy.data();
	};
	for (uint32_t j = 0; j < h && !inside; j++)
	{
		const uint16_t *ra = bayerRow(2 * j, rowA);
		const uint16_t *rb = bayerRow(2 * j + 1, rowB);
		int16_t *c0 = plane[0].data() + static_cast<size_t>(j) * tw;
		int16_t *c1 = plane[1].data() + static_cast<size_t>(j) * tw;
		for (uint32_t x = 0; x < hw; x++)
		{
			c0[x] = static_cast<int16_t>(curve.fwd[ra[2 * x] >> 4] - 2048);
			c1[x] = static_cast<int16_t>(curve.fwd[ra[2 * x + 1] >> 4] - 2048);
			c0[hw + x] = static_cast<int16_t>(curve.fwd[rb[2 * x] >> 4] - 2048);
			c1[hw + x] = static_cast<int16_t>(curve.fwd[rb[2 * x + 1] >> 4] - 2048);
		}
	}

	/* the DCT leaves its output transposed (see aanColumns): flat index
	 * u*8+v holds natural coefficient v*8+u */
	float recipT[64];
	int zigzagT[64];
	for (int f = 0; f < 64; f++)
		recipT[f] = recip[(f % 8) * 8 + f / 8];
	for (int k = 0; k < 64; k++)
		zigzagT[k] = (kNatural[k] % 8) * 8 + kNatural[k] / 8;
	ZigZag zig;
	zig.init(zigzagT);

	/* block b of component c, and its row stride */
	auto blockSrc = [&](int c, uint32_t b, int16_t *tmp, uint32_t &stride) -> const int16_t *
	{
		if (!inside)
		{
			stride = tw;
			return plane[c].data() + static_cast<size_t>(b / bw) * 8 * tw + (b % bw) * 8;
		}
		/* plane row j's left half is Bayer row 2j, its right half 2j + 1 */
		const uint32_t j0 = (b / bw) * 8, xs = (b % bw) * 8;
		const uint32_t half = xs >= hw ? 1 : 0, px = xs - half * hw;
		for (uint32_t r = 0; r < 8; r++)
		{
			const uint32_t y = std::min(2 * (j0 + r) + half, vh - 1);
			const uint16_t *row = reinterpret_cast<const uint16_t *>(s.data + static_cast<size_t>(y0 + y) * s.stride) +
								  x0 + 2 * px + c;
			int16_t *t = tmp + 8 * r;
			for (int k = 0; k < 8; k++)
				t[k] = static_cast<int16_t>(curve.fwd[row[2 * k] >> 4] - 2048);
		}
		stride = 8;
		return tmp;
	};
	alignas(16) int16_t blockTmp[64];
	uint32_t blockStride = 0;

	LossyHuff own;
	const LossyHuff *t = use;
	if (!use)
	{
		uint32_t dcFreq[2][256] = {}, acFreq[2][256] = {};
		if (build)
			for (int c = 0; c < 2; c++)
			{
				for (int k = 0; k <= 15; k++)
					dcFreq[c][k] = 1;
				acFreq[c][0x00] = acFreq[c][0xF0] = 1;
				for (int r = 0; r < 16; r++)
					for (int sz = 1; sz <= 14; sz++)
						acFreq[c][(r << 4) | sz] = 1;
			}
		for (int c = 0; c < 2; c++)
		{
			coef[c].resize(static_cast<size_t>(nblk) * 64);
			nzMask[c].resize(nblk);
			int16_t *coefC = coef[c].data();
			uint64_t *maskC = nzMask[c].data();
			int prevDc = 0;
			for (uint32_t b = 0; b < nblk; b++)
			{
				int16_t *zz = coefC + static_cast<size_t>(b) * 64;
				const int16_t *src = blockSrc(c, b, blockTmp, blockStride);
				dctQuantBlock(src, blockStride, recipT, zig, zz, maskC[b]);
				countBlock(zz, maskC[b], prevDc, dcFreq[c], acFreq[c]);
			}
			buildHuff(dcFreq[c], own.dc[c]);
			buildHuff(acFreq[c], own.ac[c]);
		}
		if (build)
			*build = own;
		t = &own;
	}

	o.u8(0xFF); o.u8(0xD8);                                     /* SOI */
	o.u8(0xFF); o.u8(0xDB); o.u16(2 + 1 + 128);                 /* DQT, 16-bit */
	o.u8(0x10);
	for (int k = 0; k < 64; k++)
		o.u16(Q[kNatural[k]]);
	writeDHT(o, 0x00, t->dc[0]);
	writeDHT(o, 0x10, t->ac[0]);
	writeDHT(o, 0x01, t->dc[1]);
	writeDHT(o, 0x11, t->ac[1]);
	o.u8(0xFF); o.u8(0xC1); o.u16(14);                          /* SOF1 */
	o.u8(12);
	o.u16(static_cast<uint16_t>(h));
	o.u16(static_cast<uint16_t>(tw));
	o.u8(2);
	o.u8(0); o.u8(0x11); o.u8(0);
	o.u8(1); o.u8(0x11); o.u8(0);

	for (int c = 0; c < 2 && !o.overflow; c++)
	{
		o.u8(0xFF); o.u8(0xDA); o.u16(8);                       /* SOS, one component */
		o.u8(1);
		o.u8(static_cast<uint8_t>(c));
		o.u8(static_cast<uint8_t>(c ? 0x11 : 0x00));
		o.u8(0); o.u8(63); o.u8(0);

		WideBitWriter bwr(o);
		int prevDc = 0;
		thread_local AcLut acLutTls;
		AcLut &acLut = acLutTls;
		acLut.fill(t->ac[c]);
		if (use)
		{
			/* one pass: transform a block and code it straight away */
			alignas(16) int16_t zz[64];
			uint64_t mask;
			for (uint32_t b = 0; b < nblk && !o.overflow; b++)
			{
				const int16_t *src = blockSrc(c, b, blockTmp, blockStride);
				dctQuantBlock(src, blockStride, recipT, zig, zz, mask);
				emitBlock(bwr, zz, mask, prevDc, t->dc[c], t->ac[c], acLut);
			}
		}
		else
			for (uint32_t b = 0; b < nblk && !o.overflow; b++)
				emitBlock(bwr, coef[c].data() + static_cast<size_t>(b) * 64, nzMask[c][b], prevDc, t->dc[c],
						  t->ac[c], acLut);
		bwr.flush();
	}
	o.u8(0xFF); o.u8(0xD9);                                     /* EOI */
}

/* The fewest tiles of at most preferred samples that cover n, as even as
 * 16-alignment allows: 3840 -> 4 x 960, 2160 -> 3 x 720, 1600 -> 3 x 544.
 * Padding rows past the frame cost as much to code as real ones, and
 * 1600 in 720-row tiles used to code 2160 rows. */
uint32_t evenTile(uint32_t n, uint32_t preferred)
{
	const uint32_t cap = preferred - preferred % 16;
	const uint32_t count = (n + cap - 1) / cap;
	return ((n + count - 1) / count + 15) & ~15u;
}

template <typename Fn>
bool forEachTile(const Source &src, uint8_t *out, uint8_t *out_end, Tiles &tiles, Fn &&encodeTile)
{
	const TileGrid g = tileGrid(src.width, src.height);
	tiles.offsets.assign(g.count(), 0);
	tiles.bytes.assign(g.count(), 0);
	ByteOut o{ out, out_end };
	for (uint32_t ty = 0; ty < g.down; ty++)
		for (uint32_t tx = 0; tx < g.across; tx++)
		{
			const uint32_t i = ty * g.across + tx;
			uint8_t *start = o.p;
			encodeTile(i, tx * g.tw, ty * g.th, g.tw, g.th, o);
			if (o.overflow)
				return false;
			tiles.offsets[i] = static_cast<uint32_t>(start - out);
			tiles.bytes[i] = static_cast<uint32_t>(o.p - start);
		}
	tiles.total = static_cast<size_t>(o.p - out);
	return true;
}

} // namespace

TileGrid tileGrid(uint32_t width, uint32_t height)
{
	TileGrid g;
	g.tw = evenTile(width, 960);
	g.th = evenTile(height, 720);
	g.across = (width + g.tw - 1) / g.tw;
	g.down = (height + g.th - 1) / g.th;
	return g;
}

struct HuffTables
{
	std::vector<Huff> lossless;       /* 2 per tile */
	std::vector<LossyHuff> lossy;     /* 1 per tile */
};

bool encodeLossless(const Source &src, unsigned bits, uint8_t *out, uint8_t *out_end, Tiles &tiles,
					const HuffTables *use, HuffTablesPtr *build)
{
	if (bits < 8 || bits > 16 || src.width < 2 || src.height < 1)
		return false;
	const uint32_t n = tileGrid(src.width, src.height).count();
	if (use && use->lossless.size() != 2 * n)
		use = nullptr;
	std::shared_ptr<HuffTables> fresh;
	if (!use && build)
	{
		fresh = std::make_shared<HuffTables>();
		fresh->lossless.resize(2 * n);
	}
	const bool ok = forEachTile(src, out, out_end, tiles,
								[&](uint32_t i, uint32_t x0, uint32_t y0, uint32_t tw, uint32_t th, ByteOut &o)
								{
									losslessTile(src, bits, x0, y0, tw, th, o,
												 use ? &use->lossless[2 * i] : nullptr,
												 fresh ? &fresh->lossless[2 * i] : nullptr);
								});
	if (ok && fresh)
		*build = fresh;
	return ok;
}

double gpLogK(double iso, bool clearHdr)
{
	if (clearHdr)
		return 30.0;
	const double lg = std::log2(std::clamp(iso, 100.0, 800.0) / 100.0);
	return lg <= 2.0 ? 30.0 * std::pow(3.0 / 30.0, lg / 2.0) : 3.0 * std::pow(1.0 / 3.0, lg - 2.0);
}

void buildLogCurve(LogCurve &curve, double K, const uint16_t *linear, double black, double white)
{
	constexpr double kWorkingMax = 4094.0;  /* code of white; 4095 is headroom */
	constexpr double kBelowBlack = 24.0;    /* codes kept for signal below black */
	const double span = kWorkingMax - kBelowBlack;
	const double lnK = K > 0 ? std::log1p(K) : 1.0;
	const double slope0 = K > 0 ? K / lnK : 1.0;  /* F'(0): the toe continues linearly */

	curve.K = K;
	for (int i = 0; i < 4096; i++)
	{
		const double L = linear ? linear[i] : i;
		const double u = (L - black) / (white - black);
		double code;
		if (u >= 0)
		{
			const double uc = std::min(u, 1.0);
			code = kBelowBlack + (K > 0 ? std::log1p(K * uc) / lnK : uc) * span;
		}
		else
			code = kBelowBlack + u * slope0 * span;
		curve.fwd[i] = static_cast<uint16_t>(std::clamp(std::lround(code), 0L, 4095L));
	}

	auto lin = [&](int c)
	{
		const double y = (c - kBelowBlack) / span;
		if (c < kBelowBlack)
			return y / slope0;
		return K > 0 ? std::expm1(y * lnK) / K : y;
	};
	const double lin0 = lin(0);      /* negative: the deepest code below black */
	const double P = std::ceil(-lin0 * 65535.0 / (1.0 - lin0));
	curve.pedestal = static_cast<uint16_t>(P);
	for (int c = 0; c < 4096; c++)
		curve.inv[c] = static_cast<uint16_t>(std::clamp(std::lround(P + lin(c) * (65535.0 - P)), 0L, 65535L));
}

bool encodeLossy(const Source &src, const LogCurve &curve, int scale, uint8_t *out, uint8_t *out_end,
				 Tiles &tiles, const HuffTables *use, HuffTablesPtr *build)
{
	if (src.width < 16 || src.height < 16)
		return false;
	uint16_t Q[64];
	float recip[64];
	for (int n = 0; n < 64; n++)
	{
		Q[n] = static_cast<uint16_t>(std::clamp((kBaseQ[n] * scale + 50) / 100, 1, 65535));
		recip[n] = 1.0f / (Q[n] * kAanScale[n / 8] * kAanScale[n % 8] * 8.0f);
	}
	const uint32_t n = tileGrid(src.width, src.height).count();
	if (use && use->lossy.size() != n)
		use = nullptr;
	std::shared_ptr<HuffTables> fresh;
	if (!use && build)
	{
		fresh = std::make_shared<HuffTables>();
		fresh->lossy.resize(n);
	}
	const bool ok = forEachTile(src, out, out_end, tiles,
								[&](uint32_t i, uint32_t x0, uint32_t y0, uint32_t tw, uint32_t th, ByteOut &o)
								{
									lossyTile(src, curve, Q, recip, x0, y0, tw, th, o,
											  use ? &use->lossy[i] : nullptr, fresh ? &fresh->lossy[i] : nullptr);
								});
	if (ok && fresh)
		*build = fresh;
	return ok;
}

} // namespace cdng
