#pragma once

namespace filters
{

/**
 * @brief 2nd-Order High-Pass Butterworth Filter, 3 independent channels
 *
 * Coefficients are designed at run time (bilinear transform with cut-off pre-warping) for the given cut-off and
 * sample rate. Uses Direct Form II Transposed structure executed in double precision
 * to prevent numerical accumulation errors.
 */
class HighPassFilter {
public:
    /**
     * @brief Constructs the filter for f_cutoff = 80 Hz @ f_sample = 500 Hz (HITL simulation rate).
     */
    HighPassFilter();

    /**
     * @brief Designs the filter coefficients and resets the filter state.
     * @param cutoff_hz      Cut-off frequency [Hz], must be in (0, sample_rate_hz / 2)
     * @param sample_rate_hz Rate at which update() / update3D() is called [Hz], must be > 0
     * @return true when the design succeeded. On invalid input the filter becomes a pass-through and false is returned.
     */
    bool configure(double cutoff_hz, double sample_rate_hz);

    /**
     * @brief RMS gain of the filter for white noise input: sqrt(sum of the squared impulse response).
     *        Output rms = input rms * gain for white noise, dividing by it normalises the shaped noise to unit rms.
     */
    double whiteNoiseRmsGain() const;

    /**
     * @brief Process a single scalar sample through the filter (channel 0).
     * @param input Raw signal sample (e.g., raw acceleration sample in m/s^2)
     * @return High-pass filtered sample
     */
    double update(double input);

    /**
     * @brief Process a 3-axis vector sample (e.g., Vector3d IMU sample)
     * @param input_x X-axis sample
     * @param input_y Y-axis sample
     * @param input_z Z-axis sample
     * @param out_x High-pass filtered X output
     * @param out_y High-pass filtered Y output
     * @param out_z High-pass filtered Z output
     */
    void update3D(double input_x, double input_y, double input_z,
                  double& out_x, double& out_y, double& out_z);

    /**
     * @brief Reset internal filter states to zero.
     */
    void reset();

private:
    // Biquad High-Pass Coefficients (a0 normalised to 1), pass-through until configured
    double b0_ = 1.0;
    double b1_ = 0.0;
    double b2_ = 0.0;

    double a1_ = 0.0;
    double a2_ = 0.0;

    // Filter state delays for 3 independent channels (X, Y, Z)
    double d1_[3]{0.0, 0.0, 0.0};
    double d2_[3]{0.0, 0.0, 0.0};
};

}
