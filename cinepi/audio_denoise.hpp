#pragma once

#include <complex>
#include <cstdint>
#include <vector>

/* Stationary noise reduction for a finished take.
 *
 * Built for the steady noise a camera makes itself: the cooling fan (a
 * broadband hiss plus tones that move with its speed) and electrical
 * whine. It tracks the noise floor of each frequency band as the minimum
 * of the smoothed spectrum over the last ~2 s, so the estimate follows the
 * fan when it changes speed but doesn't learn speech, which never sits
 * still that long. The gain per band is a decision-directed Wiener gain
 * (Ephraim-Malah), which avoids the warbling "musical noise" of plain
 * spectral subtraction, and it never cuts more than max_reduction_db.
 *
 * One gain is computed from all channels together and applied to each,
 * so a stereo image doesn't shift.
 *
 * STFT: 2048-point sqrt-Hann analysis and synthesis with 75% overlap,
 * which reconstructs exactly when the gain is 1. process() and flush()
 * together return exactly as many frames as were pushed, time-aligned.
 */
class NoiseReducer {
public:
    NoiseReducer(int channels, int rate, double max_reduction_db);

    // Interleaved float frames in; processed frames appended to out.
    void process(const float *in, int64_t frames, std::vector<float> &out);
    // Call once after the last process(); appends the remaining frames.
    void flush(std::vector<float> &out);

    // Mean gain applied so far, in dB (<= 0), for the log.
    double averageGainDb() const;

private:
    static constexpr int N = 2048;
    static constexpr int H = N / 4;
    static constexpr int K = N / 2 + 1;

    void run(std::vector<float> &out);
    void frame(int64_t start);
    void emit(int64_t upto, std::vector<float> &out);
    void fft(std::vector<std::complex<float>> &a, bool inverse) const;

    int ch_;
    float gmin_;

    std::vector<float> window_;                  // sqrt-Hann
    std::vector<std::complex<float>> twiddle_;
    std::vector<int> bitrev_;

    // Stream state. in_ and acc_ share a base: index 0 is padded
    // sample base_. The stream is padded with N - H zeros up front so the
    // first real sample gets a full set of overlapping frames.
    std::vector<float> in_;
    std::vector<float> acc_;
    int64_t base_ = 0;          // padded index of in_[0]
    int64_t next_frame_ = 0;    // padded index of the next frame's start
    int64_t emitted_ = 0;       // padded index of the next sample to emit
    int64_t pushed_ = 0;        // real frames pushed
    bool flushing_ = false;

    // Per-band state
    std::vector<float> smooth_;       // smoothed power
    std::vector<float> sub_min_;      // minimum within the current sub-window
    std::vector<std::vector<float>> mins_;  // minima of the last sub-windows
    int sub_count_ = 0;
    int mins_filled_ = 0;
    int mins_pos_ = 0;
    std::vector<float> prev_gain_;
    std::vector<float> prev_snr_;
    bool first_ = true;

    std::vector<std::vector<std::complex<float>>> spec_;
    double gain_db_sum_ = 0.0;
    int64_t gain_frames_ = 0;
};
