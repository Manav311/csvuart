#ifndef PPG_HRV_ANALYSIS_H
#define PPG_HRV_ANALYSIS_H

#include <stdio.h>
#include <zephyr/kernel.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>

// Math constants (for compatibility)
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Constants
#define FS 200                    // Sampling frequency in Hz
#define WIN_SEC 30                // Window size in seconds
#define OVL_SEC 25                // Overlap in seconds
#define WIN_SAMP (WIN_SEC * FS)   // Window size in samples (6000)
#define STEP_SAMP ((WIN_SEC - OVL_SEC) * FS)  // Step size (1000)

#define MAX_PEAKS 200             // Maximum number of peaks
#define MAX_SEGMENTS 1000         // Maximum number of segments

// Structure definitions
typedef struct {
    float *data;
    int length;
    int capacity;
} DynamicArray;

typedef struct {
    float *peaks;
    float *onsets;
    float *vpg;
    int peak_count;
    int onset_count;
    int vpg_length;
} PeakDetectionResult;

typedef struct {
    float hr_mean;
    float sdnn;
    float rmssd;
    bool is_valid;
} SegmentFeatures;

// Utility function prototypes
float custom_mean(const float *arr, int length);
float custom_std(const float *arr, int length);
float custom_median(const float *arr, int length); // Changed to const
float custom_max(const float *arr, int length);
float custom_min(const float *arr, int length);
void custom_diff(const float *arr, int length, float *output);
void manual_sort(float *arr, int length);
void manual_sort_int(int *arr, int length); 
float robust_mad(const float *arr, int length); // Changed to const
void reverse_array(const float *arr, int length, float *output);
void remove_dc_offset(const float *input, int length, float *output);

// Dynamic array functions
DynamicArray* create_dynamic_array(int initial_capacity);
void append_dynamic_array(DynamicArray *arr, float value);
void free_dynamic_array(DynamicArray *arr);

// Signal processing function prototypes
void custom_median_filter(const float *input, int length, float *output);
void even_mirror_pad(const float *x, int length, int pad_len, float *xp);
void iir_filter_direct_form_i(const float *x, int x_len, const float *b, int b_len,
                               const float *a, int a_len, float *y);

// Biquad filter structure for numerical stability
typedef struct {
    float b0, b1, b2;  // Numerator coefficients
    float a1, a2;      // Denominator coefficients (a0 = 1)
} BiquadCoeffs;

void apply_biquad_filter(const float *x, int x_len, const BiquadCoeffs *sos, int num_sections, float *y);

// Preprocessing function prototypes
void preprocess_ppg(const float *seg_raw, int win_samp, float *seg_filt);

// Peak detection function prototype
PeakDetectionResult vpg_peak_onset_detection(const float *seg_filt, int length, int Fs);
void free_peak_detection_result(PeakDetectionResult *result);

// Main processing function
void process_ppg_acc_data(const char *csv_filename);

#endif // PPG_HRV_ANALYSIS_H
