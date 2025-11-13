#include "ppg_hrv_analysis.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(utility_functions, CONFIG_LOG_DEFAULT_LEVEL);

// ============ Dynamic Array Functions ============
DynamicArray* create_dynamic_array(int initial_capacity) {
    DynamicArray *arr = (DynamicArray*)k_malloc(sizeof(DynamicArray));
    if (!arr) {
        LOG_ERR("Failed to allocate DynamicArray struct");
        return NULL;
    }
    arr->capacity = initial_capacity > 0 ? initial_capacity : 10;
    arr->length = 0;
    arr->data = (float*)k_malloc(arr->capacity * sizeof(float));
    if (!arr->data) {
        LOG_ERR("Failed to allocate data for DynamicArray");
        k_free(arr);
        return NULL;
    }
    return arr;
}

void append_dynamic_array(DynamicArray *arr, float value) {
    if (arr->length >= arr->capacity) {
        // Use more conservative growth to reduce memory pressure
        int new_capacity;
        if (arr->capacity > 0) {
            new_capacity = arr->capacity + (arr->capacity / 2); // 1.5x growth
            if (new_capacity < arr->capacity + 10) {
                new_capacity = arr->capacity + 10; // Minimum growth
            }
        } else {
            new_capacity = 10; // Initial growth
        }

        float *new_data = (float*)k_malloc(new_capacity * sizeof(float));
        if (!new_data) {
            LOG_ERR("Failed to reallocate dynamic array (current=%d, requested=%d)",
                    arr->capacity, new_capacity);
            // This is a critical failure, but we'll just return to avoid a crash.
            return;
        }
        memcpy(new_data, arr->data, arr->length * sizeof(float));
        k_free(arr->data);
        arr->data = new_data;
        arr->capacity = new_capacity;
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

float custom_median(const float *arr, int length) {
    if (length <= 0) return 0.0;

    // Use stack allocation for very small arrays only, heap for others
    // Small threshold to avoid stack overflow
    #define MEDIAN_STACK_THRESHOLD 32
    float stack_buffer[MEDIAN_STACK_THRESHOLD];
    float *sorted_copy;
    bool using_heap = false;

    if (length <= MEDIAN_STACK_THRESHOLD) {
        sorted_copy = stack_buffer;
    } else {
        sorted_copy = (float*)k_malloc(length * sizeof(float));
        if (!sorted_copy) {
            LOG_ERR("Failed to allocate memory for sorting in custom_median (length=%d)", length);
            return 0.0;
        }
        using_heap = true;
    }

    memcpy(sorted_copy, arr, length * sizeof(float));
    manual_sort(sorted_copy, length);

    float median_val;
    if (length % 2 == 1) {
        median_val = sorted_copy[length / 2];
    } else {
        median_val = 0.5 * (sorted_copy[length / 2 - 1] + sorted_copy[length / 2]);
    }

    if (using_heap) {
        k_free(sorted_copy);
    }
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

float robust_mad(const float *arr, int length) {
    if (length <= 0) return 0.0;

    // For very large arrays, use standard deviation as approximation
    // MAD ≈ 0.6745 * std_dev for normal distributions
    // This avoids expensive median calculations on large arrays
    if (length > 1000) {
        float std_val = custom_std(arr, length);
        return 0.6745f * std_val; // MAD approximation
    }

    // For smaller arrays, use exact MAD calculation
    float median_val = custom_median(arr, length);

    // Allocate memory for absolute deviations
    float *abs_dev = (float*)k_malloc(length * sizeof(float));
    if (!abs_dev) {
        LOG_ERR("Failed to allocate memory for absolute deviations in robust_mad (length=%d)", length);
        // Fallback to std approximation
        float std_val = custom_std(arr, length);
        return 0.6745f * std_val;
    }

    // Calculate absolute deviations
    for (int i = 0; i < length; i++) {
        abs_dev[i] = fabs(arr[i] - median_val);
    }

    // Calculate median of absolute deviations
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
    // Use a static window on the stack to avoid heap fragmentation from repeated malloc/free.
    // The window size is always 5.
    float window_copy[5];

    for (int ii = 0; ii < length; ii++) {
        int L = (ii - 2 > 0) ? ii - 2 : 0;
        int R = (ii + 2 < length - 1) ? ii + 2 : length - 1;
        
        int window_size = R - L + 1;
        // Copy the window segment to a temporary buffer for sorting
        for (int k = 0; k < window_size; k++) {
            window_copy[k] = input[L + k];
        }
        
        // Sort the temporary buffer in-place
        manual_sort(window_copy, window_size);
        
        // Calculate median from the sorted copy
        if (window_size % 2 == 1) {
            output[ii] = window_copy[window_size / 2];
        } else {
            output[ii] = 0.5 * (window_copy[window_size / 2 - 1] + window_copy[window_size / 2]);
        }
    }
}

void even_mirror_pad(const float *x, int length, int pad_len, float *xp) {
    // Left padding
    for (int i = 0; i < pad_len; i++) {
        xp[i] = 2.0 * x[0] - x[pad_len - 1 - i];
    }
    
    // Copy original signal
    memcpy(xp + pad_len, x, length * sizeof(float));
    
    // Right padding
    for (int i = 0; i < pad_len; i++) {
        xp[pad_len + length + i] = 2.0 * x[length - 1] - x[length - 2 - i];
    }
}

// Biquad filter using Direct Form II Transposed (most numerically stable)
// Memory-efficient implementation: uses only ONE temporary buffer by ping-ponging
void apply_biquad_filter(const float *x, int x_len, const BiquadCoeffs *sos, int num_sections, float *y) {
    // Use Direct Form II Transposed for each biquad section
    // This is the most numerically stable IIR filter implementation

    // Strategy: For 2 sections, we only need ONE temp buffer
    // Section 0: x -> y (output to final buffer first)
    // Section 1: y -> y (in-place processing)

    if (num_sections == 0) {
        memcpy(y, x, x_len * sizeof(float));
        return;
    }

    // Process first section: input -> output
    BiquadCoeffs coeff = sos[0];
    float z1 = 0.0f, z2 = 0.0f;

    for (int n = 0; n < x_len; n++) {
        float x_n = x[n];
        float y_n = coeff.b0 * x_n + z1;
        z1 = coeff.b1 * x_n - coeff.a1 * y_n + z2;
        z2 = coeff.b2 * x_n - coeff.a2 * y_n;
        y[n] = y_n;
    }

    // Process remaining sections in-place (y -> y)
    for (int section = 1; section < num_sections; section++) {
        coeff = sos[section];
        z1 = 0.0f;
        z2 = 0.0f;

        for (int n = 0; n < x_len; n++) {
            float x_n = y[n];  // Read from output buffer
            float y_n = coeff.b0 * x_n + z1;
            z1 = coeff.b1 * x_n - coeff.a1 * y_n + z2;
            z2 = coeff.b2 * x_n - coeff.a2 * y_n;
            y[n] = y_n;  // Write back to same buffer
        }
    }
}

void iir_filter_direct_form_i(const float *x, int x_len, const float *b, int b_len,
                               const float *a, int a_len, float *y) {
    // This function is deprecated - kept for compatibility but not recommended
    // High-order IIR filters in Direct Form I are numerically unstable
    LOG_WRN("Using deprecated Direct Form I IIR filter - expect numerical instability");

    // Initialize output to zero
    memset(y, 0, x_len * sizeof(float));

    // Numerical stability threshold - prevent runaway feedback
    const float MAX_OUTPUT = 1e6f;

    for (int n = 0; n < x_len; n++) {
        float acc = 0.0;

        // Feed-forward (numerator)
        for (int k = 0; k < b_len; k++) {
            int idx = n - k;
            if (idx >= 0) {
                acc += b[k] * x[idx];
            }
        }

        // Feedback (denominator) - check for instability
        for (int k = 1; k < a_len; k++) {
            int idx = n - k;
            if (idx >= 0) {
                float feedback = a[k] * y[idx];
                // Check for numerical instability
                if (isnan(feedback) || isinf(feedback) || fabs(y[idx]) > MAX_OUTPUT) {
                    LOG_ERR("IIR filter feedback unstable at n=%d, k=%d: y[%d]=%.6f, a[%d]=%.6f",
                            n, k, idx, y[idx], k, a[k]);
                    // Reset to prevent further instability
                    y[n] = 0.0;
                    return;
                }
                acc -= feedback;
            }
        }

        // Divide by a[0] (normalize)
        y[n] = acc / a[0];

        // Clamp output to prevent runaway
        if (isnan(y[n]) || isinf(y[n]) || fabs(y[n]) > MAX_OUTPUT) {
            LOG_ERR("IIR filter output unstable at n=%d: y[n]=%.6f, acc=%.6f", n, y[n], acc);
            y[n] = 0.0;
        }
    }
}
