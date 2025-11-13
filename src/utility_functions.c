#include "ppg_hrv_analysis.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(your_module_name); // e.g., LOG_MODULE_REGISTER(hr_peak)

// ============ Dynamic Array Functions ============
DynamicArray* create_dynamic_array(int initial_capacity) {
    DynamicArray *arr = (DynamicArray*)k_malloc(sizeof(DynamicArray));
    arr->capacity = initial_capacity > 0 ? initial_capacity : 10;
    arr->length = 0;
    arr->data = (float*)k_malloc(arr->capacity * sizeof(float));
    return arr;
}

void append_dynamic_array(DynamicArray *arr, float value) {
    if (arr->length >= arr->capacity) {
        arr->capacity *= 2;
        arr->data = (float*)realloc(arr->data, arr->capacity * sizeof(float));
    }
    arr->data[arr->length++] = value;
}

void k_free_dynamic_array(DynamicArray *arr) {
    if (arr) {
        k_free(arr->data);
        k_free(arr);
    }
}

// ============ Statistical Functions ============
float custom_mean(const float *arr, int length) {
    if (length <= 0) return 0.0;
    
    float sum = 0.0;
    for (int i = 0; i < length; i++) {
        sum += arr[i];
    }
    return sum / length;
}

float custom_std(const float *arr, int length) {
    if (length <= 0) return 0.0;
    
    float mean_val = custom_mean(arr, length);
    float sum_sq = 0.0;
    
    for (int i = 0; i < length; i++) {
        float diff = arr[i] - mean_val;
        sum_sq += diff * diff;
    }
    
    return sqrt(sum_sq / length);
}

float custom_median(float *arr, int length) {
    if (length <= 0) return 0.0;
    
    // Create a copy for sorting
    float *sorted = (float*)k_malloc(length * sizeof(float));
    memcpy(sorted, arr, length * sizeof(float));
    
    manual_sort(sorted, length);
    
    float median_val;
    if (length % 2 == 1) {
        median_val = sorted[length / 2];
    } else {
        median_val = 0.5 * (sorted[length / 2 - 1] + sorted[length / 2]);
    }
    
    k_free(sorted);
    return median_val;
}

float custom_max(const float *arr, int length) {
    if (length <= 0) return 0.0;
    
    float max_val = arr[0];
    for (int i = 1; i < length; i++) {
        if (arr[i] > max_val) {
            max_val = arr[i];
        }
    }
    return max_val;
}

float custom_min(const float *arr, int length) {
    if (length <= 0) return 0.0;
    
    float min_val = arr[0];
    for (int i = 1; i < length; i++) {
        if (arr[i] < min_val) {
            min_val = arr[i];
        }
    }
    return min_val;
}

void custom_diff(const float *arr, int length, float *output) {
    for (int i = 0; i < length - 1; i++) {
        output[i] = arr[i + 1] - arr[i];
    }
}

// ============ Array Operations ============
void manual_sort(float *arr, int length) {
    // Bubble sort
    for (int i = 0; i < length - 1; i++) {
        for (int j = 0; j < length - i - 1; j++) {
            if (arr[j] > arr[j + 1]) {
                float temp = arr[j];
                arr[j] = arr[j + 1];
                arr[j + 1] = temp;
            }
        }
    }
}

void manual_sort_int(int *arr, int length) {
    // Bubble sort for integers
    for (int i = 0; i < length - 1; i++) {
        for (int j = 0; j < length - i - 1; j++) {
            if (arr[j] > arr[j + 1]) {
                int temp = arr[j];
                arr[j] = arr[j + 1];
                arr[j + 1] = temp;
            }
        }
    }
}

float robust_mad(float *arr, int length) {
    if (length <= 0) return 0.0;
    
    // Calculate median
    float median_val = custom_median(arr, length);
    
    // Calculate absolute deviations
    float *abs_dev = (float*)k_malloc(length * sizeof(float));
    for (int i = 0; i < length; i++) {
        abs_dev[i] = fabs(arr[i] - median_val);
    }
    
    // MAD is median of absolute deviations
    float mad_val = custom_median(abs_dev, length);
    
    k_free(abs_dev);
    return mad_val;
}

void reverse_array(const float *arr, int length, float *output) {
    for (int i = 0; i < length; i++) {
        output[i] = arr[length - 1 - i];
    }
}

void remove_dc_offset(const float *input, int length, float *output) {
    float mean_val = custom_mean(input, length);
    for (int i = 0; i < length; i++) {
        output[i] = input[i] - mean_val;
    }
}

// ============ Signal Processing Functions ============
void custom_median_filter(const float *input, int length, float *output) {
    for (int ii = 0; ii < length; ii++) {
        int L = (ii - 2 > 0) ? ii - 2 : 0;
        int R = (ii + 2 < length - 1) ? ii + 2 : length - 1;
        
        int window_size = R - L + 1;
        float *window = (float*)k_malloc(window_size * sizeof(float));
        
        for (int k = 0; k < window_size; k++) {
            window[k] = input[L + k];
        }
        
        output[ii] = custom_median(window, window_size);
        k_free(window);
    }
}

void even_mirror_pad(const float *x, int length, int pad_len, float *xp) {
    // Left padding
    for (int i = 0; i < pad_len; i++) {
        xp[i] = 2.0 * x[0] - x[pad_len - i];
    }
    
    // Copy original signal
    memcpy(xp + pad_len, x, length * sizeof(float));
    
    // Right padding
    for (int i = 0; i < pad_len; i++) {
        xp[pad_len + length + i] = 2.0 * x[length - 1] - x[length - 2 - i];
    }
}

void iir_filter_direct_form_i(const float *x, int x_len, const float *b, int b_len, 
                               const float *a, int a_len, float *y) {
    // Initialize output to zero
    memset(y, 0, x_len * sizeof(float));
    
    for (int n = 0; n < x_len; n++) {
        float acc = 0.0;
        
        // Feed-forward (numerator)
        for (int k = 0; k < b_len; k++) {
            int idx = n - k;
            if (idx >= 0) {
                acc += b[k] * x[idx];
            }
        }
        
        // Feedback (denominator)
        for (int k = 1; k < a_len; k++) {
            int idx = n - k;
            if (idx >= 0) {
                acc -= a[k] * y[idx];
            }
        }
        
        y[n] = acc;
    }
}
