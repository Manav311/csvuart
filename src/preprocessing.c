#include "ppg_hrv_analysis.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(preprocessing, CONFIG_LOG_DEFAULT_LEVEL);

// PPG Filter coefficients (Butterworth 4th order, 0.5-15 Hz @ 200 Hz)
static const float PPG_B[] = {
    0.001581995445491144, 0, -0.006327981781964577, 0, 
    0.009491972672946866, 0, -0.006327981781964577, 0, 
    0.001581995445491144
};

static const float PPG_A[] = {
    1, -6.788610706233722, 20.22215598743998, -34.54865146586934, 
    37.046890483039, -25.54153282082958, 11.05827997071961, 
    -2.748926772446658, 0.3003953259411615
};

static const int PPG_FILTER_ORDER = 9;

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
    // Step 1: Calculate padding length
    int M = PPG_FILTER_ORDER;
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
        LOG_ERR("Failed to allocate memory for preprocessing buffers.");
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
    iir_filter_direct_form_i(buf1, padded_len, PPG_B, PPG_FILTER_ORDER, PPG_A, PPG_FILTER_ORDER, buf2);

    // Step 6: Reverse for backward pass (buf2 -> buf1)
    reverse_array(buf2, padded_len, buf1);

    // Step 7: Backward IIR filter (buf1 -> buf2)
    iir_filter_direct_form_i(buf1, padded_len, PPG_B, PPG_FILTER_ORDER, PPG_A, PPG_FILTER_ORDER, buf2);

    // Step 8: Reverse back and unpad into final output buffer (buf2 -> seg_filt)
    reverse_array(buf2, padded_len, buf1); // Reverse into buf1
    memcpy(seg_filt, buf1 + pad_len, win_samp * sizeof(float)); // Unpad from buf1

    // Step 9: Final DC offset removal (in-place)
    remove_dc_offset(seg_filt, win_samp, seg_filt);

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
