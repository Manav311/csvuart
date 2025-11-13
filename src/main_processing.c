#include "ppg_hrv_analysis.h"
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(your_module_name); // e.g., LOG_MODULE_REGISTER(hr_peak)
#define MAX_LINE_LENGTH 1024

typedef struct {
    float *timestamp;
    float *ppg_raw;
    int length;
} SignalData;

void k_free_signal_data(SignalData *data) {
    if (data->timestamp) k_free(data->timestamp);
    if (data->ppg_raw) k_free(data->ppg_raw);
}

SignalData load_csv_data(const char *filename) {
    SignalData data;
    data.timestamp = NULL;
    data.ppg_raw = NULL;
    data.length = 0;
    
    FILE *file = fopen(filename, "r");
    if (!file) {
        LOG_INF(stderr, "Error: Cannot open file %s\n", filename);
        return data;
    }
    
    // Count lines first
    char line[MAX_LINE_LENGTH];
    int line_count = 0;
    
    // Skip header
    if (fgets(line, sizeof(line), file)) {
        line_count = 0;
    }
    
    while (fgets(line, sizeof(line), file)) {
        line_count++;
    }
    
    // Allocate memory
    data.timestamp = (float*)k_malloc(line_count * sizeof(float));
    data.ppg_raw = (float*)k_malloc(line_count * sizeof(float));

    
    // Read data
    rewind(file);
    
    // Skip header again
    fgets(line, sizeof(line), file);
    
    int idx = 0;
    while (fgets(line, sizeof(line), file) && idx < line_count) {
        float ts, ppg, ax, ay, az;
        int parsed = sscanf(line, "%lf,%lf,%lf,%lf,%lf", &ts, &ppg, &ax, &ay, &az);
        
        if (parsed == 5) {
            data.timestamp[idx] = ts;
            data.ppg_raw[idx] = ppg;
            idx++;
        }
    }
    
    data.length = idx;
    fclose(file);
    
    LOG_INF("Loaded %d samples from CSV file\n", data.length);
    return data;
}

void process_ppg_acc_data(const char *csv_filename) {
    LOG_INF("=== PPG Signal Processing ===\n\n");
    
    // Load data
    SignalData data = load_csv_data(csv_filename);
    if (data.length == 0) {
        LOG_INF(stderr, "Error: No data loaded\n");
        return;
    }
    
    // Calculate number of segments
    int N = data.length;
    int nSegments = (N - WIN_SAMP) / STEP_SAMP + 1;
    
    if (nSegments <= 0) {
        LOG_INF(stderr, "Error: Not enough data for even one segment\n");
        k_free_signal_data(&data);
        return;
    }
    
    LOG_INF("Total segments: %d\n", nSegments);
    LOG_INF("Window size: %d samples (%d seconds)\n", WIN_SAMP, WIN_SEC);
    LOG_INF("Step size: %d samples (%d seconds)\n\n", STEP_SAMP, WIN_SEC - OVL_SEC);
    
    // Allocate results arrays
    SegmentFeatures *features = (SegmentFeatures*)k_malloc(nSegments * sizeof(SegmentFeatures));
    
    // Process each segment
    for (int seg = 0; seg < nSegments; seg++) {
        int idx_start = seg * STEP_SAMP;
        
        // Extract current segment
        float *seg_raw = &data.ppg_raw[idx_start];

        
        // Preprocess signals
        float *ppg_filt = (float*)k_malloc(WIN_SAMP * sizeof(float));

        
        preprocess_ppg(seg_raw, WIN_SAMP, ppg_filt);

    
        // ========== Peak Detection ==========
        PeakDetectionResult peak_result = vpg_peak_onset_detection(ppg_filt, WIN_SAMP, FS);
        
        // ========== Quality Assessment ==========
        float seg_range = custom_max(ppg_filt, WIN_SAMP) - custom_min(ppg_filt, WIN_SAMP);
        float seg_median_val = custom_median(ppg_filt, WIN_SAMP);
        
        // Calculate MAD
        float *abs_dev = (float*)k_malloc(WIN_SAMP * sizeof(float));
        for (int i = 0; i < WIN_SAMP; i++) {
            abs_dev[i] = fabs(ppg_filt[i] - seg_median_val);
        }
        float seg_mad = custom_median(abs_dev, WIN_SAMP);
        k_free(abs_dev);
        
        float flatline_thresh1 = 1e-3 * fmax(1.0, fabs(seg_median_val));
        float flatline_thresh2 = 1e-6 * fmax(1.0, fabs(seg_median_val));
        bool flatline = (seg_range < flatline_thresh1) || (seg_mad < flatline_thresh2);
        
        // Check if we have valid peaks
        bool is_valid = false;
        float HR_mean = NAN;
        float SDNN = NAN;
        float RMSSD = NAN;
        const char *status_str = "REJECTED (No peaks)";
        
        if (peak_result.peak_count >= 2) {
            // Calculate time of peaks
            float *t_peaks = (float*)k_malloc(peak_result.peak_count * sizeof(float));
            for (int i = 0; i < peak_result.peak_count; i++) {
                t_peaks[i] = peak_result.peaks[i] / FS;
            }
            
            // Calculate IBI (inter-beat intervals)
            int ibi_len = peak_result.peak_count - 1;
            float *ibi = (float*)k_malloc(ibi_len * sizeof(float));
            custom_diff(t_peaks, peak_result.peak_count, ibi);
            
            // Calculate HR
            float *HRi = (float*)k_malloc(ibi_len * sizeof(float));
            for (int i = 0; i < ibi_len; i++) {
                HRi[i] = 60.0 / ibi[i];
            }
            
            // Check HR out of bounds
            bool hr_oob = false;
            for (int i = 0; i < ibi_len; i++) {
                if (HRi[i] < 40 || HRi[i] > 200) {
                    hr_oob = true;
                    break;
                }
            }
            
            // Check RR too long
            bool rr_too_long = false;
            for (int i = 0; i < ibi_len; i++) {
                if (ibi[i] > 3.0) {
                    rr_too_long = true;
                    break;
                }
            }
            
            is_valid = !flatline && !hr_oob && !rr_too_long;
            
            if (is_valid) {
                // Clean IBI (0.3s to 2.0s)
                DynamicArray *ibi_clean = create_dynamic_array(ibi_len);
                for (int i = 0; i < ibi_len; i++) {
                    if (ibi[i] >= 0.3 && ibi[i] <= 2.0) {
                        append_dynamic_array(ibi_clean, ibi[i]);
                    }
                }
                
                if (ibi_clean->length >= 2) {
                    // Calculate HR from clean IBI
                    float *HR_clean = (float*)k_malloc(ibi_clean->length * sizeof(float));
                    for (int i = 0; i < ibi_clean->length; i++) {
                        HR_clean[i] = 60.0 / ibi_clean->data[i];
                    }
                    
                    HR_mean = custom_mean(HR_clean, ibi_clean->length);
                    SDNN = custom_std(ibi_clean->data, ibi_clean->length);
                    
                    // Calculate RMSSD
                    int dNN_len = ibi_clean->length - 1;
                    float *dNN = (float*)k_malloc(dNN_len * sizeof(float));
                    custom_diff(ibi_clean->data, ibi_clean->length, dNN);
                    
                    float *dNN_sq = (float*)k_malloc(dNN_len * sizeof(float));
                    for (int i = 0; i < dNN_len; i++) {
                        dNN_sq[i] = dNN[i] * dNN[i];
                    }
                    
                    RMSSD = sqrt(custom_mean(dNN_sq, dNN_len));
                    
                    status_str = "ACCEPTED";
                    
                    k_free(HR_clean);
                    k_free(dNN);
                    k_free(dNN_sq);
                } else {
                    status_str = "REJECTED (<2 clean IBIs)";
                    is_valid = false;
                }
                
                k_free_dynamic_array(ibi_clean);
            } else {
                status_str = "REJECTED";
            }
            
            k_free(t_peaks);
            k_free(ibi);
            k_free(HRi);
        }
        
        // Store results
        features[seg].hr_mean = HR_mean;
        features[seg].sdnn = SDNN;
        features[seg].rmssd = RMSSD;
        features[seg].is_valid = is_valid;
        
        LOG_INF("Segment %d/%d: %s, HR=%.1f\n", seg + 1, nSegments, status_str, HR_mean);
        
        // Cleanup
        k_free(ppg_filt);
        k_free_peak_detection_result(&peak_result);
    }
    
    // Print summary
    LOG_INF("\n=== Summary ===\n");
    int valid_count = 0;
    for (int i = 0; i < nSegments; i++) {
        if (features[i].is_valid) {
            valid_count++;
        }
    }
    LOG_INF("Valid segments: %d/%d (%.1f%%)\n", 
           valid_count, nSegments, 100.0 * valid_count / nSegments);
    
    
    // Cleanup
    k_free(features);
    k_free_signal_data(&data);
}
