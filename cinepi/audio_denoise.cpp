#include "audio_denoise.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kPowerSmooth = 0.85f;   // per-hop smoothing of the power spectrum (~70 ms)
constexpr int   kSubWindows  = 8;       // minimum tracked over kSubWindows x kSubLength hops
constexpr int   kSubLength   = 24;      // = 192 hops of 10.7 ms, about 2 s
constexpr float kMinBias     = 2.0f;    // minimum of the smoothed spectrum sits ~3 dB under the mean
constexpr float kDecision    = 0.98f;   // decision-directed a priori SNR weight
}

NoiseReducer::NoiseReducer(int channels, int rate, double max_reduction_db)
    : ch_(channels),
      gmin_(static_cast<float>(std::pow(10.0, -std::max(0.0, max_reduction_db) / 20.0)))
{
    (void)rate;
    window_.resize(N);
    for (int i = 0; i < N; ++i)
        window_[i] = static_cast<float>(std::sqrt(0.5 - 0.5 * std::cos(2.0 * M_PI * i / N)));

    twiddle_.resize(N / 2);
    for (int i = 0; i < N / 2; ++i)
        twiddle_[i] = std::polar(1.0f, static_cast<float>(-2.0 * M_PI * i / N));

    bitrev_.resize(N);
    int bits = 0;
    while ((1 << bits) < N) ++bits;
    for (int i = 0; i < N; ++i) {
        int r = 0;
        for (int b = 0; b < bits; ++b)
            if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        bitrev_[i] = r;
    }

    smooth_.assign(K, 0.0f);
    sub_min_.assign(K, 0.0f);
    mins_.assign(kSubWindows, std::vector<float>(K, 0.0f));
    prev_gain_.assign(K, 1.0f);
    prev_snr_.assign(K, 1.0f);
    spec_.assign(ch_, std::vector<std::complex<float>>(N));

    // Pad the front so the first real sample is covered by a full set of frames.
    in_.assign(static_cast<size_t>(N - H) * ch_, 0.0f);
    acc_.assign(in_.size(), 0.0f);
    emitted_ = N - H;
}

void NoiseReducer::fft(std::vector<std::complex<float>> &a, bool inverse) const
{
    for (int i = 0; i < N; ++i)
        if (i < bitrev_[i]) std::swap(a[i], a[bitrev_[i]]);
    for (int len = 2; len <= N; len <<= 1) {
        const int half = len / 2, step = N / len;
        for (int i = 0; i < N; i += len) {
            for (int j = 0; j < half; ++j) {
                std::complex<float> w = twiddle_[j * step];
                if (inverse) w = std::conj(w);
                const std::complex<float> u = a[i + j];
                const std::complex<float> v = a[i + j + half] * w;
                a[i + j] = u + v;
                a[i + j + half] = u - v;
            }
        }
    }
}

void NoiseReducer::process(const float *in, int64_t frames, std::vector<float> &out)
{
    in_.insert(in_.end(), in, in + frames * ch_);
    acc_.resize(in_.size(), 0.0f);
    pushed_ += frames;
    run(out);
}

void NoiseReducer::flush(std::vector<float> &out)
{
    if (flushing_)
        return;
    flushing_ = true;
    // Zeros past the end let the last real samples get all their frames.
    in_.resize(in_.size() + static_cast<size_t>(N) * ch_, 0.0f);
    acc_.resize(in_.size(), 0.0f);
    run(out);
    emit((N - H) + pushed_, out);
}

void NoiseReducer::run(std::vector<float> &out)
{
    const int64_t available = base_ + static_cast<int64_t>(in_.size()) / ch_;
    while (next_frame_ + N <= available) {
        frame(next_frame_);
        next_frame_ += H;
        emit(next_frame_, out);   // everything before the next frame's start is final
    }

    const int64_t drop = std::min(next_frame_, emitted_) - base_;
    if (drop > 8 * N) {
        in_.erase(in_.begin(), in_.begin() + drop * ch_);
        acc_.erase(acc_.begin(), acc_.begin() + drop * ch_);
        base_ += drop;
    }
}

void NoiseReducer::emit(int64_t upto, std::vector<float> &out)
{
    const int64_t end = std::min(upto, static_cast<int64_t>(N - H) + pushed_);
    for (int64_t i = emitted_; i < end; ++i)
        for (int c = 0; c < ch_; ++c)
            out.push_back(acc_[(i - base_) * ch_ + c]);
    emitted_ = std::max(emitted_, end);
}

void NoiseReducer::frame(int64_t start)
{
    const float *x = &in_[(start - base_) * ch_];

    std::vector<float> power(K, 0.0f);
    for (int c = 0; c < ch_; ++c) {
        auto &s = spec_[c];
        for (int i = 0; i < N; ++i)
            s[i] = std::complex<float>(x[i * ch_ + c] * window_[i], 0.0f);
        fft(s, false);
        for (int k = 0; k < K; ++k)
            power[k] += std::norm(s[k]);
    }
    for (int k = 0; k < K; ++k)
        power[k] /= ch_;

    // Noise floor: minimum of the smoothed power over the last ~2 s.
    if (first_) {
        smooth_ = power;
        sub_min_ = power;
        for (auto &m : mins_) m = power;
        first_ = false;
    } else {
        for (int k = 0; k < K; ++k)
            smooth_[k] = kPowerSmooth * smooth_[k] + (1.0f - kPowerSmooth) * power[k];
    }
    for (int k = 0; k < K; ++k)
        sub_min_[k] = std::min(sub_min_[k], smooth_[k]);
    if (++sub_count_ == kSubLength) {
        mins_[mins_pos_] = sub_min_;
        mins_pos_ = (mins_pos_ + 1) % kSubWindows;
        sub_min_ = smooth_;
        sub_count_ = 0;
    }

    std::vector<float> gain(K);
    for (int k = 0; k < K; ++k) {
        float noise = sub_min_[k];
        for (const auto &m : mins_)
            noise = std::min(noise, m[k]);
        noise = std::max(noise * kMinBias, 1e-20f);

        const float post = std::min(power[k] / noise, 1e4f);               // a posteriori SNR
        const float prio = kDecision * prev_gain_[k] * prev_gain_[k] * prev_snr_[k]
                         + (1.0f - kDecision) * std::max(post - 1.0f, 0.0f);  // a priori SNR
        const float g = std::max(prio / (1.0f + prio), gmin_);
        prev_gain_[k] = g;
        prev_snr_[k] = post;
        gain[k] = g;
    }

    // A little smoothing across frequency keeps isolated bins from flickering.
    std::vector<float> g2(K);
    for (int k = 0; k < K; ++k) {
        const float l = gain[std::max(k - 1, 0)], r = gain[std::min(k + 1, K - 1)];
        g2[k] = 0.25f * l + 0.5f * gain[k] + 0.25f * r;
    }

    double pin = 0.0, pout = 0.0;
    for (int k = 0; k < K; ++k) {
        pin += power[k];
        pout += power[k] * g2[k] * g2[k];
    }
    if (pin > 0.0) {
        gain_db_sum_ += 10.0 * std::log10(std::max(pout / pin, 1e-12));
        ++gain_frames_;
    }

    // sqrt-Hann in and out at 75% overlap sums to 2, and the inverse FFT
    // is unnormalised, hence 0.5 / N.
    const float scale = 0.5f / N;
    for (int c = 0; c < ch_; ++c) {
        auto &s = spec_[c];
        for (int k = 0; k < K; ++k)
            s[k] *= g2[k];
        for (int k = 1; k < N / 2; ++k)
            s[N - k] = std::conj(s[k]);
        fft(s, true);
        float *acc = &acc_[(start - base_) * ch_];
        for (int i = 0; i < N; ++i)
            acc[i * ch_ + c] += s[i].real() * window_[i] * scale;
    }
}

double NoiseReducer::averageGainDb() const
{
    return gain_frames_ ? gain_db_sum_ / gain_frames_ : 0.0;
}
