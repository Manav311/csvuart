#include "ppg_hrv_analysis.h"
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(peak_detection, CONFIG_LOG_DEFAULT_LEVEL);

#define MIN(a,b) ((a) < (b) ? (a) : (b))
#define MAX(a,b) ((a) > (b) ? (a) : (b))

PeakDetectionResult vpg_peak_onset_detection(const float *seg_filt, int length, int Fs) {
    PeakDetectionResult result;
    result.peaks = NULL;
    result.onsets = NULL;
    result.vpg = NULL;
    result.peak_count = 0;
    result.onset_count = 0;
    result.vpg_length = 0;
    
    // Calculate VPG (first derivative)
    int vpg_len = length - 1;
    float *vpg = (float*)k_malloc(vpg_len * sizeof(float));
    if (!vpg) {
        LOG_ERR("Failed to allocate memory for VPG signal");
        return result; // Return empty result
    }
    custom_diff(seg_filt, length, vpg);

    result.vpg = vpg;
    result.vpg_length = vpg_len;

    // ========== PEAK DETECTION ==========

    // 1) Find raw zero-crossings of VPG: + to -
    DynamicArray *cand_pk = create_dynamic_array(100);
    if (!cand_pk) {
        LOG_ERR("Failed to create cand_pk dynamic array");
        k_free(vpg);
        return result;
    }
    for (int i = 0; i < vpg_len - 1; i++) {
        if (vpg[i] > 0 && vpg[i + 1] <= 0) {
            append_dynamic_array(cand_pk, i + 1);
        }
    }

    LOG_INF("Found %d raw zero-crossings in VPG", cand_pk->length);
    
    // 2) Snap to local MAX within ±40 ms
    int w_snap = (int)round(0.04 * Fs);
    for (int k = 0; k < cand_pk->length; k++) {
        int idx = (int)cand_pk->data[k];
        int i0 = MAX(0, idx - w_snap);
        int i1 = MIN(length - 1, idx + w_snap);
        
        float max_val = seg_filt[i0];
        int max_idx = i0;
        for (int i = i0; i <= i1; i++) {
            if (seg_filt[i] > max_val) {
                max_val = seg_filt[i];
                max_idx = i;
            }
        }
        cand_pk->data[k] = max_idx;
    }
    
    // 3) Robust thresholds (MAD-based)
    float vpg_mad = robust_mad(vpg, vpg_len);
    float sig_mad = robust_mad((float*)seg_filt, length);
    float slope_min_pk = 0.7 * vpg_mad;
    float drop_min = 0.3 * sig_mad;

    // Debug: Check VPG signal range
    float vpg_min = vpg[0], vpg_max = vpg[0];
    for (int i = 1; i < vpg_len; i++) {
        if (vpg[i] < vpg_min) vpg_min = vpg[i];
        if (vpg[i] > vpg_max) vpg_max = vpg[i];
    }
    LOG_INF("VPG range: [%.2f, %.2f], MAD=%.2f, slope_thresh=%.2f",
            vpg_min, vpg_max, vpg_mad, slope_min_pk);
    
    // 4) Pre/post-slope checks + amplitude drop
    int w_pre = (int)round(0.08 * Fs);
    int w_post = (int)round(0.15 * Fs);
    
    bool *keep = (bool*)k_malloc(cand_pk->length * sizeof(bool));
    if (!keep) {
        LOG_ERR("Failed to allocate memory for keep flags");
        k_free_dynamic_array(cand_pk);
        k_free(vpg);
        return result;
    }

    for (int k = 0; k < cand_pk->length; k++) {
        int i0 = (int)cand_pk->data[k];
        
        // Pre-slope check
        int ip0 = MAX(0, i0 - w_pre);
        int ip1 = MIN(vpg_len - 1, i0 - 1);
        if (ip1 < ip0) ip1 = ip0;
        
        float pre_pos = 0.0;
        for (int idx = ip0; idx <= ip1; idx++) {
            if (vpg[idx] > pre_pos) {
                pre_pos = vpg[idx];
            }
        }
        
        // Post-slope check
        int jp1 = MIN(vpg_len - 1, i0 + w_post);
        float post_neg = 0.0;
        for (int idx = i0; idx <= jp1; idx++) {
            if (vpg[idx] < post_neg) {
                post_neg = vpg[idx];
            }
        }
        post_neg = -post_neg;
        
        // Amplitude drop check
        int w_drop = (int)round(0.25 * Fs);
        int j2 = MIN(length - 1, i0 + w_drop);
        float min_val_post = seg_filt[i0];
        for (int idx = i0; idx <= j2; idx++) {
            if (seg_filt[idx] < min_val_post) {
                min_val_post = seg_filt[idx];
            }
        }
        float local_drop = seg_filt[i0] - min_val_post;
        
        keep[k] = (pre_pos >= slope_min_pk) && (post_neg >= slope_min_pk) && (local_drop >= drop_min);
    }
    
    // Apply keep filter
    DynamicArray *filtered_cand_pk = create_dynamic_array(100);
    if (!filtered_cand_pk) {
        LOG_ERR("Failed to create filtered_cand_pk dynamic array");
        k_free(keep);
        k_free_dynamic_array(cand_pk);
        k_free(vpg);
        return result;
    }
    for (int k = 0; k < cand_pk->length; k++) {
        if (keep[k]) {
            append_dynamic_array(filtered_cand_pk, cand_pk->data[k]);
        }
    }

    LOG_INF("After threshold filtering: %d candidates remain (MAD thresholds: slope=%.2f, drop=%.2f)",
            filtered_cand_pk->length, robust_mad(vpg, vpg_len) * 0.7f, robust_mad((float*)seg_filt, length) * 0.3f);

    k_free(keep);
    k_free_dynamic_array(cand_pk);
    cand_pk = filtered_cand_pk;
    
    // 5) Refractory period
    int min_gap = (int)round(0.40 * Fs);
    
    // Sort candidates
    manual_sort(cand_pk->data, cand_pk->length);
    
    DynamicArray *peak_idx = create_dynamic_array(100);
    if (!peak_idx) {
        LOG_ERR("Failed to create peak_idx dynamic array");
        k_free_dynamic_array(cand_pk);
        k_free(vpg);
        return result;
    }

    if (cand_pk->length > 0) {
        append_dynamic_array(peak_idx, cand_pk->data[0]);
        
        for (int k = 1; k < cand_pk->length; k++) {
            int last_peak = (int)peak_idx->data[peak_idx->length - 1];
            int curr_cand = (int)cand_pk->data[k];
            
            if (curr_cand - last_peak >= min_gap) {
                append_dynamic_array(peak_idx, curr_cand);
            } else {
                // Replace if current is taller
                if (seg_filt[curr_cand] > seg_filt[last_peak]) {
                    peak_idx->data[peak_idx->length - 1] = curr_cand;
                }
            }
        }
    }
    
    k_free_dynamic_array(cand_pk);

    LOG_INF("After refractory period: %d final peaks detected", peak_idx->length);

    // ========== ONSET DETECTION ==========
    
    // 1) Find raw zero-crossings (- to +)
    DynamicArray *cand_on = create_dynamic_array(100);
    if (!cand_on) {
        LOG_ERR("Failed to create cand_on dynamic array");
        k_free_dynamic_array(peak_idx);
        k_free(vpg);
        return result;
    }
    for (int i = 0; i < vpg_len - 1; i++) {
        if (vpg[i] < 0 && vpg[i + 1] >= 0) {
            append_dynamic_array(cand_on, i + 1);
        }
    }
    
    // 2) Snap to local minimum within ±40 ms
    for (int k = 0; k < cand_on->length; k++) {
        int idx = (int)cand_on->data[k];
        int i0 = MAX(0, idx - w_snap);
        int i1 = MIN(length - 1, idx + w_snap);
        
        float min_val = seg_filt[i0];
        int min_idx = i0;
        for (int i = i0; i <= i1; i++) {
            if (seg_filt[i] < min_val) {
                min_val = seg_filt[i];
                min_idx = i;
            }
        }
        cand_on->data[k] = min_idx;
    }
    
    // 3) Refractory period for onsets
    manual_sort(cand_on->data, cand_on->length);
    
    DynamicArray *onset_idx = create_dynamic_array(100);
    if (!onset_idx) {
        LOG_ERR("Failed to create onset_idx dynamic array");
        k_free_dynamic_array(cand_on);
        k_free_dynamic_array(peak_idx);
        k_free(vpg);
        return result;
    }
    if (cand_on->length > 0) {
        append_dynamic_array(onset_idx, cand_on->data[0]);
        
        for (int k = 1; k < cand_on->length; k++) {
            int last_onset = (int)onset_idx->data[onset_idx->length - 1];
            int curr_cand = (int)cand_on->data[k];
            
            if (curr_cand - last_onset >= min_gap) {
                append_dynamic_array(onset_idx, curr_cand);
            } else {
                // Replace if current has stronger slope
                int w_slope = (int)round(0.10 * Fs);
                
                // Current slope
                int i1_curr = MIN(vpg_len - 1, curr_cand + w_slope);
                float current_slope = 0.0;
                for (int idx = curr_cand; idx <= i1_curr; idx++) {
                    if (vpg[idx] > current_slope) {
                        current_slope = vpg[idx];
                    }
                }
                
                // Previous slope
                int i1_prev = MIN(vpg_len - 1, last_onset + w_slope);
                float prev_slope = 0.0;
                for (int idx = last_onset; idx <= i1_prev; idx++) {
                    if (vpg[idx] > prev_slope) {
                        prev_slope = vpg[idx];
                    }
                }
                
                if (current_slope > prev_slope) {
                    onset_idx->data[onset_idx->length - 1] = curr_cand;
                }
            }
        }
    }
    
    k_free_dynamic_array(cand_on);
    
    // Prepare result
    result.peak_count = peak_idx->length;
    result.onset_count = onset_idx->length;
    
    if (result.peak_count > 0) {
        result.peaks = (float*)k_malloc(result.peak_count * sizeof(float));
        memcpy(result.peaks, peak_idx->data, result.peak_count * sizeof(float));
    }
    
    if (result.onset_count > 0) {
        result.onsets = (float*)k_malloc(result.onset_count * sizeof(float));
        memcpy(result.onsets, onset_idx->data, result.onset_count * sizeof(float));
    }
    
    k_free_dynamic_array(peak_idx);
    k_free_dynamic_array(onset_idx);
    
    return result;
}

void free_peak_detection_result(PeakDetectionResult *result) {
    if (result->peaks) k_free(result->peaks);
    if (result->onsets) k_free(result->onsets);
    if (result->vpg) k_free(result->vpg);
}
