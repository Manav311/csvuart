#include "ppg_hrv_analysis.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(your_module_name); // e.g., LOG_MODULE_REGISTER(hr_peak)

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
    // Step 1: Median filter
    float *seg_med = (float*)k_malloc(win_samp * sizeof(float));
    custom_median_filter(seg_raw, win_samp, seg_med);
    
    // Step 2: Remove DC offset
    float *x0 = (float*)k_malloc(win_samp * sizeof(float));
    remove_dc_offset(seg_med, win_samp, x0);
    
    // Step 3: Calculate padding length
    int M = PPG_FILTER_ORDER;
    int pad_len = 3 * (M - 1);
    if (pad_len > win_samp - 2) {
        pad_len = win_samp - 2;
    }
    if (pad_len < 1) {
        pad_len = 1;
    }
    
    // Step 4: Even mirror padding
    int padded_len = win_samp + 2 * pad_len;
    float *xp = (float*)k_malloc(padded_len * sizeof(float));
    even_mirror_pad(x0, win_samp, pad_len, xp);
    
    // Step 5: Forward IIR filter
    float *y_fwd = (float*)k_malloc(padded_len * sizeof(float));
    iir_filter_direct_form_i(xp, padded_len, PPG_B, PPG_FILTER_ORDER, PPG_A, PPG_FILTER_ORDER, y_fwd);
    
    // Step 6: Reverse for backward pass
    float *y_fwd_rev = (float*)k_malloc(padded_len * sizeof(float));
    reverse_array(y_fwd, padded_len, y_fwd_rev);
    
    // Step 7: Backward IIR filter
    float *y_bwd = (float*)k_malloc(padded_len * sizeof(float));
    iir_filter_direct_form_i(y_fwd_rev, padded_len, PPG_B, PPG_FILTER_ORDER, PPG_A, PPG_FILTER_ORDER, y_bwd);
    
    // Step 8: Reverse back
    float *y_fb = (float*)k_malloc(padded_len * sizeof(float));
    reverse_array(y_bwd, padded_len, y_fb);
    
    // Step 9: Unpad
    float *unpadded = (float*)k_malloc(win_samp * sizeof(float));
    memcpy(unpadded, y_fb + pad_len, win_samp * sizeof(float));
    
    // Step 10: Final DC offset removal
    remove_dc_offset(unpadded, win_samp, seg_filt);
    
    // Cleanup
    k_free(seg_med);
    k_free(x0);
    k_free(xp);
    k_free(y_fwd);
    k_free(y_fwd_rev);
    k_free(y_bwd);
    k_free(y_fb);
    k_free(unpadded);
}

void preprocess_acc(const float *seg_raw, int win_samp, float *seg_filt) {
    // Step 1: Median filter
    float *seg_med = (float*)k_malloc(win_samp * sizeof(float));
    custom_median_filter(seg_raw, win_samp, seg_med);
    
    // Step 2: Remove DC offset
    float *x0 = (float*)k_malloc(win_samp * sizeof(float));
    remove_dc_offset(seg_med, win_samp, x0);
    
    // Step 3: Calculate padding length
    int M = ACC_FILTER_ORDER;
    int pad_len = 3 * (M - 1);
    if (pad_len > win_samp - 2) {
        pad_len = win_samp - 2;
    }
    if (pad_len < 1) {
        pad_len = 1;
    }
    
    // Step 4: Even mirror padding
    int padded_len = win_samp + 2 * pad_len;
    float *xp = (float*)k_malloc(padded_len * sizeof(float));
    even_mirror_pad(x0, win_samp, pad_len, xp);
    
    // Step 5: Forward IIR filter
    float *y_fwd = (float*)k_malloc(padded_len * sizeof(float));
    iir_filter_direct_form_i(xp, padded_len, ACC_B, ACC_FILTER_ORDER, ACC_A, ACC_FILTER_ORDER, y_fwd);
    
    // Step 6: Reverse for backward pass
    float *y_fwd_rev = (float*)k_malloc(padded_len * sizeof(float));
    reverse_array(y_fwd, padded_len, y_fwd_rev);
    
    // Step 7: Backward IIR filter
    float *y_bwd = (float*)k_malloc(padded_len * sizeof(float));
    iir_filter_direct_form_i(y_fwd_rev, padded_len, ACC_B, ACC_FILTER_ORDER, ACC_A, ACC_FILTER_ORDER, y_bwd);
    
    // Step 8: Reverse back
    float *y_fb = (float*)k_malloc(padded_len * sizeof(float));
    reverse_array(y_bwd, padded_len, y_fb);
    
    // Step 9: Unpad
    float *unpadded = (float*)k_malloc(win_samp * sizeof(float));
    memcpy(unpadded, y_fb + pad_len, win_samp * sizeof(float));
    
    // Step 10: Final DC offset removal
    remove_dc_offset(unpadded, win_samp, seg_filt);
    
    // Cleanup
    k_free(seg_med);
    k_free(x0);
    k_free(xp);
    k_free(y_fwd);
    k_free(y_fwd_rev);
    k_free(y_bwd);
    k_free(y_fb);
    k_free(unpadded);
}
