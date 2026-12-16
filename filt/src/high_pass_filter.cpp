#include "high_pass_filter.hpp"

#include <cmath>

namespace filters
{

HighPassFilter::HighPassFilter() {
    configure(80.0, 500.0);
}

bool HighPassFilter::configure(double cutoff_hz, double sample_rate_hz) {
    reset();

    const bool valid = std::isfinite(cutoff_hz) && std::isfinite(sample_rate_hz) && (sample_rate_hz > 0.0) && (cutoff_hz > 0.0) &&
                       (cutoff_hz < (0.5 * sample_rate_hz));
    if (!valid) {
        // pass-through
        b0_ = 1.0;
        b1_ = 0.0;
        b2_ = 0.0;
        a1_ = 0.0;
        a2_ = 0.0;
        return false;
    }

    // Bilinear transform of the analog 2nd order Butterworth high-pass, cut-off pre-warped
    const double k    = std::tan(M_PI * cutoff_hz / sample_rate_hz);
    const double k2   = k * k;
    const double norm = 1.0 / (1.0 + (M_SQRT2 * k) + k2);

    b0_ = norm;
    b1_ = -2.0 * norm;
    b2_ = norm;
    a1_ = 2.0 * (k2 - 1.0) * norm;
    a2_ = (1.0 - (M_SQRT2 * k) + k2) * norm;
    return true;
}

double HighPassFilter::whiteNoiseRmsGain() const {
    // Impulse response energy of the biquad (DF2T). Poles are inside the unit circle, 4096 samples are plenty
    // for any cut-off above ~0.5 % of the sample rate
    double d1     = 0.0;
    double d2     = 0.0;
    double sum_sq = 0.0;

    for (int n = 0; n < 4096; ++n) {
        const double in  = (0 == n) ? 1.0 : 0.0;
        const double out = b0_ * in + d1;
        d1               = b1_ * in - a1_ * out + d2;
        d2               = b2_ * in - a2_ * out;
        sum_sq += out * out;
    }

    return std::sqrt(sum_sq);
}

void HighPassFilter::reset() {
    for (int i = 0; i < 3; ++i) {
        d1_[i] = 0.0;
        d2_[i] = 0.0;
    }
}

double HighPassFilter::update(double input) {
    // Direct Form II Transposed Difference Equation for Channel 0
    const double output = b0_ * input + d1_[0];
    d1_[0] = b1_ * input - a1_ * output + d2_[0];
    d2_[0] = b2_ * input - a2_ * output;

    return output;
}

void HighPassFilter::update3D(double input_x, double input_y, double input_z,
                             double& out_x, double& out_y, double& out_z) {
    const double in[3] = {input_x, input_y, input_z};
    double out[3];

    for (int i = 0; i < 3; ++i) {
        out[i] = b0_ * in[i] + d1_[i];
        d1_[i] = b1_ * in[i] - a1_ * out[i] + d2_[i];
        d2_[i] = b2_ * in[i] - a2_ * out[i];
    }

    out_x = out[0];
    out_y = out[1];
    out_z = out[2];
}

}
