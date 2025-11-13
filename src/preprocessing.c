#include "ppg_hrv_analysis.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(preprocessing, CONFIG_LOG_DEFAULT_LEVEL);

// PPG Filter coefficients as Second-Order Sections (SOS) - Butterworth 4th order, 0.5-15 Hz @ 200 Hz
// A 4th-order filter has 2 biquad sections
// Each biquad has form: y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
// Coefficients calculated using scipy.signal.butter(4, [0.5, 15], 'bandpass', fs=200, output='sos')
static const BiquadCoeffs PPG_SOS[] = {
    // Section 1
    {
        .b0 = 0.06575893958485665,
        .b1 = 0.0,
        .b2 = -0.06575893958485665,
        .a1 = -1.7338676836551993,
        .a2 = 0.8684821208302867
    },
    // Section 2
    {
        .b0 = 1.0,
        .b1 = 0.0,
        .b2 = -1.0,
        .a1 = -1.8850928380546877,
        .a2 = 0.9113526381767811
    }
};

static const int PPG_NUM_SECTIONS = 2;

// ACC Filter coefficients (Butterworth 4th order, 3-11 Hz @ 200 Hz)
static const float ACC_B[] = {
    0.000183216023369609, 0, -0.0007328640934784361, 0, 
    0.001099296140217654, 0, -0.0007328640934784361, 0, 
    0.000183216023369609
};

static const float ACC_A[] = {
    1, -7.224163591308816, 22.95862029872697, -41.92627192866173, 
    48.12271256334235, -35.55142228952965, 16.50917184691135, 
    -4.406124281448878, 0.5174781997880409
};

static const int ACC_FILTER_ORDER = 9;

void preprocess_ppg(const float *seg_raw, int win_samp, float *seg_filt) {
    // Debug: Check input signal range
    float raw_min = seg_raw[0], raw_max = seg_raw[0];
    for (int i = 1; i < win_samp; i++) {
        if (seg_raw[i] < raw_min) raw_min = seg_raw[i];
        if (seg_raw[i] > raw_max) raw_max = seg_raw[i];
    }
    LOG_INF("Input PPG range: [%.0f, %.0f], amplitude: %.0f", raw_min, raw_max, raw_max - raw_min);

    // Step 1: Calculate padding length for biquad filter
    // Each biquad section has order 2, total order = 2 * num_sections
    int filter_order = 2 * PPG_NUM_SECTIONS;  // 4th order total
    int pad_len = 3 * (filter_order - 1);  // Standard padding for filtfilt
    if (pad_len > win_samp - 2) {
        pad_len = win_samp - 2;
    }
    pad_len = MAX(1, pad_len);

    // Step 2: Allocate memory for padded signals. These will be reused.
    int padded_len = win_samp + 2 * pad_len;
    float *buf1 = (float*)k_malloc(padded_len * sizeof(float));
    float *buf2 = (float*)k_malloc(padded_len * sizeof(float));
    if (!buf1 || !buf2) {
        LOG_ERR("Failed to allocate memory for preprocessing buffers.");
        if(buf1) k_free(buf1);
        if(buf2) k_free(buf2);
        memset(seg_filt, 0, win_samp * sizeof(float)); // Return zeroed signal on failure
        return;
    }

    // Step 3: Median filter (output to seg_filt temporarily)
    custom_median_filter(seg_raw, win_samp, seg_filt);

    // Step 4: Remove DC offset and normalize to prevent filter overflow
    remove_dc_offset(seg_filt, win_samp, seg_filt); // In-place

    // Find amplitude for normalization
    float dc_min = seg_filt[0], dc_max = seg_filt[0];
    for (int i = 1; i < win_samp; i++) {
        if (seg_filt[i] < dc_min) dc_min = seg_filt[i];
        if (seg_filt[i] > dc_max) dc_max = seg_filt[i];
    }
    float amplitude = dc_max - dc_min;
    float scale_factor = 1.0f;

    // Normalize to ±1 range to prevent IIR filter overflow
    if (amplitude > 2.0f) {
        scale_factor = amplitude / 2.0f;
        for (int i = 0; i < win_samp; i++) {
            seg_filt[i] /= scale_factor;
        }
        LOG_INF("After DC removal and normalization (scale=%.0f): [%.2f, %.2f]",
                scale_factor, dc_min/scale_factor, dc_max/scale_factor);
    } else {
        LOG_INF("After DC removal: [%.2f, %.2f], amplitude: %.2f", dc_min, dc_max, amplitude);
    }

    even_mirror_pad(seg_filt, win_samp, pad_len, buf1);

    // Step 5: Forward biquad filter (buf1 -> buf2) - much more stable than Direct Form I
    apply_biquad_filter(buf1, padded_len, PPG_SOS, PPG_NUM_SECTIONS, buf2);

    // Step 6: Reverse for backward pass (buf2 -> buf1)
    reverse_array(buf2, padded_len, buf1);

    // Step 7: Backward biquad filter (buf1 -> buf2) for zero-phase filtering (filtfilt)
    apply_biquad_filter(buf1, padded_len, PPG_SOS, PPG_NUM_SECTIONS, buf2);

    // Step 8: Reverse back and unpad into final output buffer (buf2 -> seg_filt)
    reverse_array(buf2, padded_len, buf1); // Reverse into buf1
    memcpy(seg_filt, buf1 + pad_len, win_samp * sizeof(float)); // Unpad from buf1

    // Step 9: Final DC offset removal (in-place)
    remove_dc_offset(seg_filt, win_samp, seg_filt);

    // Debug: Check final filtered signal
    float filt_min = seg_filt[0], filt_max = seg_filt[0];
    for (int i = 1; i < win_samp; i++) {
        if (seg_filt[i] < filt_min) filt_min = seg_filt[i];
        if (seg_filt[i] > filt_max) filt_max = seg_filt[i];
    }
    LOG_INF("After filtering: [%.2f, %.2f], amplitude: %.2f", filt_min, filt_max, filt_max - filt_min);

    // Step 10: Cleanup
    k_free(buf1);
    k_free(buf2);
}

void preprocess_acc(const float *seg_raw, int win_samp, float *seg_filt) {
    // Step 1: Calculate padding length
    int M = ACC_FILTER_ORDER;
    int pad_len = 3 * (M - 1);
    if (pad_len > win_samp - 2) {
        pad_len = win_samp - 2;
    }
    pad_len = MAX(1, pad_len);

    // Step 2: Allocate memory for padded signals. These will be reused.
    int padded_len = win_samp + 2 * pad_len;
    float *buf1 = (float*)k_malloc(padded_len * sizeof(float));
    float *buf2 = (float*)k_malloc(padded_len * sizeof(float));
    if (!buf1 || !buf2) {
        LOG_ERR("Failed to allocate memory for ACC preprocessing buffers.");
        if(buf1) k_free(buf1);
        if(buf2) k_free(buf2);
        memset(seg_filt, 0, win_samp * sizeof(float)); // Return zeroed signal on failure
        return;
    }

    // Step 3: Median filter (output to seg_filt temporarily)
    custom_median_filter(seg_raw, win_samp, seg_filt);

    // Step 4: Remove DC offset and pad into buf1
    remove_dc_offset(seg_filt, win_samp, seg_filt); // In-place
    even_mirror_pad(seg_filt, win_samp, pad_len, buf1);

    // Step 5: Forward IIR filter (buf1 -> buf2)
    iir_filter_direct_form_i(buf1, padded_len, ACC_B, ACC_FILTER_ORDER, ACC_A, ACC_FILTER_ORDER, buf2);

    // Step 6: Reverse for backward pass (buf2 -> buf1)
    reverse_array(buf2, padded_len, buf1);

    // Step 7: Backward IIR filter (buf1 -> buf2)
    iir_filter_direct_form_i(buf1, padded_len, ACC_B, ACC_FILTER_ORDER, ACC_A, ACC_FILTER_ORDER, buf2);

    // Step 8: Reverse back and unpad into final output buffer (buf2 -> seg_filt)
    reverse_array(buf2, padded_len, buf1); // Reverse into buf1
    memcpy(seg_filt, buf1 + pad_len, win_samp * sizeof(float)); // Unpad from buf1

    // Step 9: Final DC offset removal (in-place)
    remove_dc_offset(seg_filt, win_samp, seg_filt);

    // Step 10: Cleanup
    k_free(buf1);
    k_free(buf2);
}
