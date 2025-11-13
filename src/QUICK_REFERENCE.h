/*******************************************************************************
 * PPG & Accelerometer Signal Processing - Quick Reference Guide
 * 
 * This file provides a quick overview of the C implementation
 ******************************************************************************/

// ============================================================================
// COMPILATION
// ============================================================================

// Windows (MinGW/GCC):
// gcc -o ppg_hrv_analysis.exe main.c main_processing.c utility_functions.c preprocessing.c peak_detection.c -lm -Wall -O2

// Linux/macOS:
// make
// OR
// gcc -o ppg_hrv_analysis main.c main_processing.c utility_functions.c preprocessing.c peak_detection.c -lm -Wall -O2

// ============================================================================
// USAGE
// ============================================================================

// Default (uses hardcoded CSV path):
// ./ppg_hrv_analysis

// Custom CSV file:
// ./ppg_hrv_analysis path/to/data.csv

// ============================================================================
// FILE ORGANIZATION
// ============================================================================

/*
ppg_hrv_analysis.h          - All declarations, structures, constants
├── main.c                  - Entry point, argument parsing
├── main_processing.c       - Main loop, CSV I/O, windowing, feature extraction
├── utility_functions.c     - Statistical & array operations
├── preprocessing.c         - IIR filtering, median filtering, padding
└── peak_detection.c        - VPG-based peak and onset detection
*/

// ============================================================================
// KEY FUNCTIONS BY MODULE
// ============================================================================

// --- UTILITY_FUNCTIONS.C ---
// Statistical operations
float custom_mean(const float *arr, int length);
float custom_std(const float *arr, int length);
float custom_median(float *arr, int length);
float custom_max(const float *arr, int length);
float custom_min(const float *arr, int length);
float robust_mad(float *arr, int length);

// Array operations
void custom_diff(const float *arr, int length, float *output);
void manual_sort(float *arr, int length);
void reverse_array(const float *arr, int length, float *output);
void remove_dc_offset(const float *input, int length, float *output);

// Signal processing primitives
void custom_median_filter(const float *input, int length, float *output);
void even_mirror_pad(const float *x, int length, int pad_len, float *xp);
void iir_filter_direct_form_i(const float *x, int x_len, const float *b, int b_len, 
                               const float *a, int a_len, float *y);

// Dynamic array management
DynamicArray* create_dynamic_array(int initial_capacity);
void append_dynamic_array(DynamicArray *arr, float value);
void free_dynamic_array(DynamicArray *arr);


// --- PREPROCESSING.C ---
void preprocess_ppg(const float *seg_raw, int win_samp, float *seg_filt);
void preprocess_acc(const float *seg_raw, int win_samp, float *seg_filt);

// Both functions perform:
// 1. Median filter (5-point)
// 2. DC offset removal
// 3. Mirror padding
// 4. Forward IIR filter
// 5. Backward IIR filter (zero-phase)
// 6. Unpadding
// 7. Final DC removal


// --- PEAK_DETECTION.C ---
PeakDetectionResult vpg_peak_onset_detection(const float *seg_filt, int length, int Fs);
void free_peak_detection_result(PeakDetectionResult *result);

// Peak detection performs:
// 1. Calculate VPG (first derivative)
// 2. Find zero-crossings (+ to -)
// 3. Snap to local maxima
// 4. Apply MAD-based thresholds
// 5. Validate slopes and amplitude
// 6. Apply refractory period (400ms)
// 7. Detect onsets (zero-crossings - to +)


// --- MAIN_PROCESSING.C ---
void process_ppg_acc_data(const char *csv_filename);

// Main processing pipeline:
// 1. Load CSV data
// 2. Calculate number of segments
// 3. For each segment:
//    a. Extract window
//    b. Preprocess PPG and ACC
//    c. Calculate motion features (VM_RMS, Tilt)
//    d. Detect peaks
//    e. Validate signal quality
//    f. Calculate HR/HRV metrics
// 4. Save results to CSV

// ============================================================================
// DATA STRUCTURES
// ============================================================================

// Dynamic array for variable-length data
typedef struct {
    float *data;
    int length;
    int capacity;
} DynamicArray;

// Peak detection results
typedef struct {
    float *peaks;       // Array of peak indices
    float *onsets;      // Array of onset indices
    float *vpg;         // VPG signal
    int peak_count;
    int onset_count;
    int vpg_length;
} PeakDetectionResult;

// Per-segment features
typedef struct {
    float vm_rms;       // Vector magnitude RMS
    float tilt_mean;    // Mean tilt angle
    float tilt_std;     // Tilt standard deviation
    float hr_mean;      // Mean heart rate (bpm)
    float sdnn;         // SDNN (HRV metric)
    float rmssd;        // RMSSD (HRV metric)
    bool is_valid;       // Quality flag
} SegmentFeatures;

// Input signal data
typedef struct {
    float *timestamp;
    float *ppg_raw;
    float *acc_x;
    float *acc_y;
    float *acc_z;
    int length;
} SignalData;

// ============================================================================
// CONSTANTS
// ============================================================================

#define FS 200                      // Sampling frequency (Hz)
#define WIN_SEC 30                  // Window size (seconds)
#define OVL_SEC 25                  // Overlap (seconds)
#define WIN_SAMP 6000              // Window size (samples)
#define STEP_SAMP 1000             // Step size (samples)

// Filter coefficients (pre-computed)
// PPG: Butterworth 4th order, 0.5-15 Hz @ 200 Hz
// ACC: Butterworth 4th order, 3-11 Hz @ 200 Hz

// ============================================================================
// TYPICAL USAGE PATTERN
// ============================================================================

/*
// 1. Load data from CSV
SignalData data = load_csv_data("data.csv");

// 2. Process each segment
for (int seg = 0; seg < num_segments; seg++) {
    // 2a. Extract segment
    float *seg_ppg = &data.ppg_raw[seg * STEP_SAMP];
    
    // 2b. Preprocess
    float *ppg_filt = (float*)malloc(WIN_SAMP * sizeof(float));
    preprocess_ppg(seg_ppg, WIN_SAMP, ppg_filt);
    
    // 2c. Detect peaks
    PeakDetectionResult peaks = vpg_peak_onset_detection(ppg_filt, WIN_SAMP, FS);
    
    // 2d. Calculate metrics
    if (peaks.peak_count >= 2) {
        // Calculate HR, HRV, etc.
    }
    
    // 2e. Cleanup
    free(ppg_filt);
    free_peak_detection_result(&peaks);
}

// 3. Cleanup
free_signal_data(&data);
*/

// ============================================================================
// MEMORY MANAGEMENT RULES
// ============================================================================

/*
1. Every malloc() needs a free()
2. DynamicArray objects need free_dynamic_array()
3. PeakDetectionResult needs free_peak_detection_result()
4. SignalData needs free_signal_data()
5. Custom median creates temporary sorted array (auto-freed)
6. Preprocessing creates many temporary buffers (all freed)
*/

// ============================================================================
// VALIDATION CRITERIA
// ============================================================================

/*
A segment is marked VALID if ALL of the following are true:
1. Signal is not a flatline
2. Heart rate is between 40-200 bpm
3. No RR intervals > 3.0 seconds
4. At least 2 clean IBI measurements (0.3-2.0s range)
*/

// ============================================================================
// OUTPUT FILES
// ============================================================================

/*
output_results.csv format:
Segment,VM_RMS,Tilt_Mean,Tilt_Std,HR_Mean,SDNN,RMSSD,Valid
1,0.1234,15.67,2.34,72.5,0.045,0.023,1
2,0.2345,16.78,3.45,71.2,0.056,0.034,1
...

Valid: 1 = accepted, 0 = rejected
*/

// ============================================================================
// DEBUGGING TIPS
// ============================================================================

/*
1. Check array bounds: common source of crashes
2. Verify CSV format: must match expected columns
3. Check memory leaks: use valgrind (Linux) or sanitizers
4. Compare with MATLAB: use same input data
5. Print intermediate values: add printf() statements
6. Check NaN propagation: use isnan() from math.h
*/

// ============================================================================
// PERFORMANCE OPTIMIZATION
// ============================================================================

/*
Optimization opportunities:
1. Replace bubble sort with qsort() - O(n log n)
2. Use SIMD for vector operations (SSE/AVX)
3. Multi-thread segment processing (OpenMP)
4. Pre-allocate buffers instead of repeated malloc/free
5. Use memory pools for small allocations
6. Profile with gprof or perf
*/

// ============================================================================
// COMMON ERRORS
// ============================================================================

/*
Error: "Cannot open file"
- Check file path is correct
- Use absolute path or ensure file is in working directory

Error: "Segmentation fault"
- Array out of bounds access
- Dangling pointer (freed memory access)
- NULL pointer dereference

Error: "No valid segments"
- Check data quality
- Verify sampling rate matches FS constant
- Check filter coefficients are correct

Error: "Memory leak detected"
- Missing free() call
- Early return without cleanup
- Exception/error path doesn't free resources
*/

// ============================================================================
// MATLAB vs C COMPARISON
// ============================================================================

/*
Operation          | MATLAB            | C Implementation
-------------------|-------------------|----------------------------------
Mean               | mean(arr)         | custom_mean(arr, len)
Standard dev       | std(arr)          | custom_std(arr, len)
Median             | median(arr)       | custom_median(arr, len)
Difference         | diff(arr)         | custom_diff(arr, len, output)
Sorting            | sort(arr)         | manual_sort(arr, len)
Filter design      | butter(4, [f1 f2])| Pre-computed coefficients
Zero-phase filter  | filtfilt(b,a,x)   | Forward + backward IIR passes
CSV reading        | readtable()       | Manual fscanf parsing
Array append       | arr = [arr; val]  | append_dynamic_array()
*/

// ============================================================================
// CONTACT & SUPPORT
// ============================================================================

/*
For questions about this implementation:
1. Read the README.md file
2. Check CONVERSION_ANALYSIS.md for detailed explanation
3. Compare with original MATLAB code
4. Review comments in source files
*/

/*******************************************************************************
 * End of Quick Reference Guide
 ******************************************************************************/
