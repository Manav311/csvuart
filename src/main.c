/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

/** @file
 *  @brief Nordic UART Bridge Service (NUS) sample
 */
#include <uart_async_adapter.h>

#include <zephyr/types.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/usb/usb_device.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <soc.h>
#include <dk_buttons_and_leds.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/logging/log.h>

#include <stdlib.h>          /* for strtol */

/* Include for the PPG/HRV signal processing library */
#include "ppg_hrv_analysis.h"

#define LOG_MODULE_NAME peripheral_uart
/* Use identifier here, not a string variable */
LOG_MODULE_REGISTER(peripheral_uart);

#define RUN_STATUS_LED DK_LED1
#define RUN_LED_BLINK_INTERVAL 1000

#define CON_STATUS_LED DK_LED2

#define UART_BUF_SIZE CONFIG_BT_NUS_UART_BUFFER_SIZE
#define UART_WAIT_FOR_BUF_DELAY K_MSEC(50)
#define UART_WAIT_FOR_RX CONFIG_BT_NUS_UART_RX_WAIT_TIME

static const struct device *uart = DEVICE_DT_GET(DT_CHOSEN(nordic_nus_uart));
static struct k_work_delayable uart_work;

struct uart_data_t {
	void *fifo_reserved;
	uint8_t data[UART_BUF_SIZE];
	uint16_t len;
};

static K_FIFO_DEFINE(fifo_uart_tx_data);
static K_FIFO_DEFINE(fifo_uart_rx_data);

#ifdef CONFIG_UART_ASYNC_ADAPTER
UART_ASYNC_ADAPTER_INST_DEFINE(async_adapter);
#else
#define async_adapter NULL
#endif

static void uart_cb(const struct device *dev, struct uart_event *evt, void *user_data)
{
	ARG_UNUSED(dev);

	static size_t aborted_len;
	struct uart_data_t *buf;
	static uint8_t *aborted_buf;

	switch (evt->type) {
	case UART_TX_DONE:
		LOG_DBG("UART_TX_DONE");
		if ((evt->data.tx.len == 0) ||
		    (!evt->data.tx.buf)) {
			return;
		}

		if (aborted_buf) {
			buf = CONTAINER_OF(aborted_buf, struct uart_data_t,
					   data[0]);
			aborted_buf = NULL;
			aborted_len = 0;
		} else {
			buf = CONTAINER_OF(evt->data.tx.buf, struct uart_data_t,
					   data[0]);
		}

		k_free(buf);

		buf = k_fifo_get(&fifo_uart_tx_data, K_NO_WAIT);
		if (!buf) {
			return;
		}

		if (uart_tx(uart, buf->data, buf->len, SYS_FOREVER_MS)) {
			LOG_WRN("Failed to send data over UART");
		}

		break;

	case UART_RX_RDY:
		LOG_DBG("UART_RX_RDY");
		buf = CONTAINER_OF(evt->data.rx.buf, struct uart_data_t, data[0]);
		buf->len += evt->data.rx.len;
		/* This event is triggered on every character or on timeout.
		 * The buffer is pushed to the FIFO in the UART_RX_BUF_RELEASED event.
		 */

		break;

	case UART_RX_DISABLED:
		buf = k_malloc(sizeof(*buf));
		if (buf) {
			buf->len = 0;
		} else {
			LOG_WRN("Not able to allocate UART receive buffer");
			k_work_reschedule(&uart_work, UART_WAIT_FOR_BUF_DELAY);
			return;
		}

		uart_rx_enable(uart, buf->data, sizeof(buf->data),
			       UART_WAIT_FOR_RX);

		break;

	case UART_RX_BUF_REQUEST:
		LOG_DBG("UART_RX_BUF_REQUEST");
		buf = k_malloc(sizeof(*buf));
		if (buf) {
			buf->len = 0;
			uart_rx_buf_rsp(uart, buf->data, sizeof(buf->data));
		} else {
			LOG_WRN("Not able to allocate UART receive buffer");
		}

		break;

	case UART_RX_BUF_RELEASED:
		LOG_DBG("UART_RX_BUF_RELEASED");
		buf = CONTAINER_OF(evt->data.rx_buf.buf, struct uart_data_t,
				   data[0]);

		if (buf->len > 0) {
			k_fifo_put(&fifo_uart_rx_data, buf);
		} else {
			k_free(buf);
		}

		break;

	case UART_TX_ABORTED:
		LOG_DBG("UART_TX_ABORTED");
		if (!aborted_buf) {
			aborted_buf = (uint8_t *)evt->data.tx.buf;
		}

		aborted_len += evt->data.tx.len;
		buf = CONTAINER_OF((void *)aborted_buf, struct uart_data_t,
				   data);

		uart_tx(uart, &buf->data[aborted_len],
			buf->len - aborted_len, SYS_FOREVER_MS);

		break;

	default:
		break;
	}
}

static void uart_work_handler(struct k_work *item)
{
	struct uart_data_t *buf;

	buf = k_malloc(sizeof(*buf));
	if (buf) {
		buf->len = 0;
	} else {
		LOG_WRN("Not able to allocate UART receive buffer");
		k_work_reschedule(&uart_work, UART_WAIT_FOR_BUF_DELAY);
		return;
	}

	uart_rx_enable(uart, buf->data, sizeof(buf->data), UART_WAIT_FOR_RX);
}

static bool uart_test_async_api(const struct device *dev)
{
	const struct uart_driver_api *api =
			(const struct uart_driver_api *)dev->api;

	return (api->callback_set != NULL);
}

static int uart_init(void)
{
	int err;
	int pos;
	struct uart_data_t *rx;
	struct uart_data_t *tx;

	if (!device_is_ready(uart)) {
		LOG_ERR("UART device not ready");
		return -ENODEV;
	}

	if (IS_ENABLED(CONFIG_USB_DEVICE_STACK)) {
		err = usb_enable(NULL);
		if (err && (err != -EALREADY)) {
			LOG_ERR("Failed to enable USB");
			return err;
		}
	}

	rx = k_malloc(sizeof(*rx));
	if (rx) {
		rx->len = 0;
	} else {
		return -ENOMEM;
	}

	k_work_init_delayable(&uart_work, uart_work_handler);


	if (IS_ENABLED(CONFIG_UART_ASYNC_ADAPTER) && !uart_test_async_api(uart)) {
		/* Implement API adapter */
		uart_async_adapter_init(async_adapter, uart);
		uart = async_adapter;
	}

	err = uart_callback_set(uart, uart_cb, NULL);
	if (err) {
		k_free(rx);
		LOG_ERR("Cannot initialize UART callback");
		return err;
	}

	if (IS_ENABLED(CONFIG_UART_LINE_CTRL)) {
		LOG_INF("Wait for DTR");
		while (true) {
			uint32_t dtr = 0;

			uart_line_ctrl_get(uart, UART_LINE_CTRL_DTR, &dtr);
			if (dtr) {
				break;
			}
			/* Give CPU resources to low priority threads. */
			k_sleep(K_MSEC(100));
		}
		LOG_INF("DTR set");
		err = uart_line_ctrl_set(uart, UART_LINE_CTRL_DCD, 1);
		if (err) {
			LOG_WRN("Failed to set DCD, ret code %d", err);
		}
		err = uart_line_ctrl_set(uart, UART_LINE_CTRL_DSR, 1);
		if (err) {
			LOG_WRN("Failed to set DSR, ret code %d", err);
		}
	}

	tx = k_malloc(sizeof(*tx));

	if (tx) {
		pos = snprintf(tx->data, sizeof(tx->data),
			       "Starting Nordic UART service sample\r\n");

		if ((pos < 0) || (pos >= sizeof(tx->data))) {
			k_free(rx);
			k_free(tx);
			LOG_ERR("snprintf returned %d", pos);
			return -ENOMEM;
		}

		tx->len = pos;
	} else {
		k_free(rx);
		return -ENOMEM;
	}

	err = uart_tx(uart, tx->data, tx->len, SYS_FOREVER_MS);
	if (err) {
		k_free(rx);
		k_free(tx);
		LOG_ERR("Cannot display welcome message (err: %d)", err);
		return err;
	}

	err = uart_rx_enable(uart, rx->data, sizeof(rx->data), UART_WAIT_FOR_RX);
	if (err) {
		LOG_ERR("Cannot enable uart reception (err: %d)", err);
		/* Free the rx buffer only because the tx buffer will be handled in the callback */
		k_free(rx);
	}

	return err;
}

void error(void)
{
	dk_set_leds_state(DK_ALL_LEDS_MSK, DK_NO_LEDS_MSK);

	while (true) {
		/* Spin for ever */
		k_sleep(K_MSEC(1000));
	}
}

static void configure_gpio(void)
{
	int err;

	err = dk_leds_init();
	if (err) {
		LOG_ERR("Cannot init LEDs (err: %d)", err);
	}
}

void led_blink_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);

	int blink_status = 0;

	for (;;) {
		dk_set_led(RUN_STATUS_LED, (++blink_status) % 2);
		k_sleep(K_MSEC(RUN_LED_BLINK_INTERVAL));
	}
}

int main(void)
{
	int blink_status = 0;
	int err = 0;

	configure_gpio();

	err = uart_init();
	if (err) {
		error();
	}
	
	LOG_INF("Peripheral UART sample started");

	/* The main function should not have an infinite loop. Let threads handle work. */
	return 0; /* main exits, but the kernel and threads continue to run */
}

/**
 * @brief Thread to process UART data.
 *
 * This thread waits for incoming data from the UART, which is placed
 * into a FIFO by the UART callback. It then parses the data, assuming it's
 * a series of newline-terminated numbers, and prints them to the RTT log.
 */
void uart_process_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);

	/* Dynamically allocate the large PPG buffer from the heap */
	size_t buffer_size = (WIN_SAMP + STEP_SAMP);
	float *ppg_data_buffer = k_malloc(buffer_size * sizeof(float));
	int ppg_buffer_count = 0;

	if (!ppg_data_buffer) {
		LOG_ERR("Failed to allocate main PPG data buffer. Thread cannot continue.");
		return; /* Exit thread */
	}

	for (;;) {
		/* Wait for data from UART (this buf was pushed from uart_cb / RX path) */
		struct uart_data_t *buf = k_fifo_get(&fifo_uart_rx_data, K_FOREVER);
		if (!buf) {
			/* shouldn't happen because K_FOREVER, but guard anyway */
			continue;
		}

		/* Ensure buffer is NUL-terminated for safe string operations */
		size_t len = buf->len;
		if (len >= sizeof(buf->data)) {
			len = sizeof(buf->data) - 1;
		}
		buf->data[len] = '\0';

		/* Parse numbers from the received buffer and add them to our PPG data buffer */
		char *p = (char *)buf->data;
		while (p && *p) {
			/* Skip leading whitespace/newlines */
			while (*p == '\r' || *p == '\n' || *p == ' ' || *p == '\t') p++;
			if (!*p) break;

			/* Find end of the number/line */
			char *eol = p;
			while (*eol && *eol != '\r' && *eol != '\n') eol++;
			char saved = *eol;
			*eol = '\0';

			/* Parse number and add to PPG buffer */
			char *endptr;
			double val = strtod(p, &endptr);
			if (endptr > p) { /* A valid number was parsed */
				if (ppg_buffer_count < buffer_size) {
					ppg_data_buffer[ppg_buffer_count++] = (float)val;
					/* Log progress every 1000 samples */
					if (ppg_buffer_count % 1000 == 0) {
						LOG_INF("Collected %d/%d PPG samples", ppg_buffer_count, WIN_SAMP);
					}
				} else {
					/* Buffer is full, this indicates an issue or very fast data rate */
					LOG_WRN("PPG data buffer overflow. Discarding data.");
				}
			}

			*eol = saved;
			p = eol;
		}

		/* Free the UART buffer */
		k_free(buf);

		/* If we have enough data for at least one window, process it */
		if (ppg_buffer_count >= WIN_SAMP) {
			LOG_INF("Processing a window of %d PPG samples...", WIN_SAMP);

			/* Allocate large buffers from the heap, not the stack */
			float *ppg_filt = k_malloc(WIN_SAMP * sizeof(float));
			if (!ppg_filt) {
				LOG_ERR("Failed to allocate memory for ppg_filt. Skipping processing.");
				/* Shift buffer and continue, to avoid getting stuck */
				memmove(&ppg_data_buffer[0], &ppg_data_buffer[STEP_SAMP], (ppg_buffer_count - STEP_SAMP) * sizeof(float));
				ppg_buffer_count -= STEP_SAMP;
				continue;
			}

			preprocess_ppg(ppg_data_buffer, WIN_SAMP, ppg_filt);

			PeakDetectionResult peaks = vpg_peak_onset_detection(ppg_filt, WIN_SAMP, FS);

			if (peaks.peak_count >= 2) {
				/* Calculate average Heart Rate in BPM */
				float total_ibi_sec = 0;
				for (int i = 0; i < peaks.peak_count - 1; i++) {
					total_ibi_sec += (peaks.peaks[i+1] - peaks.peaks[i]) / (float)FS;
				}
				float mean_ibi_sec = total_ibi_sec / (peaks.peak_count - 1);
				float heart_rate_bpm = 60.0f / mean_ibi_sec;
				LOG_INF("Heart Rate: %.2f BPM", heart_rate_bpm);
			} else {
				LOG_WRN("Not enough peaks detected to calculate HR.");
			}

			free_peak_detection_result(&peaks);
			k_free(ppg_filt); /* Free the heap memory */

			/* Shift buffer data for next overlapping window */
			memmove(&ppg_data_buffer[0], &ppg_data_buffer[STEP_SAMP], (ppg_buffer_count - STEP_SAMP) * sizeof(float));
			ppg_buffer_count -= STEP_SAMP;
		}
	}
}

/* Define stack and priority for the UART processing thread */
/* Reduced for nRF54L15 limited RAM */
#define UART_PROCESS_STACKSIZE 4096
#define UART_PROCESS_PRIORITY 7

K_THREAD_DEFINE(uart_process_thread_id, UART_PROCESS_STACKSIZE, uart_process_thread, NULL, NULL, NULL,
		UART_PROCESS_PRIORITY, 0, 0);

/* Define stack and priority for the LED blinking thread */
K_THREAD_DEFINE(led_blink_thread_id, 512, led_blink_thread, NULL, NULL, NULL,
		10, 0, 0);
