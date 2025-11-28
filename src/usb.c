#include "usb.h"
#include "command_handler.h"
#include "command_message.h"
#include "zbus_message.h"

#include <usbd_init.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>

LOG_MODULE_REGISTER(usb_comm, LOG_LEVEL_INF);

const struct device *const uart_dev = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);

#define RING_BUF_SIZE 1024
#define RX_BUF_SIZE 256

static uint8_t ring_buffer[RING_BUF_SIZE];
static struct ring_buf ringbuf;
static bool rx_throttled;
static struct usbd_context *usbd;

/* Statistics for sent messages */
static uint32_t adc_msg_sent_count = 0;

/* Mutex for thread-safe USB sending */
static struct k_mutex usb_send_mutex;

/* Message parsing state */
static uint8_t rx_buffer[RX_BUF_SIZE];
static size_t rx_index = 0;
static struct command_message_t current_msg;

static void msg_cb(struct usbd_context *const ctx, const struct usbd_msg *msg) {
	LOG_INF("USBD message: %s", usbd_msg_type_string(msg->type));

	if (usbd_can_detect_vbus(ctx)) {
		if (msg->type == USBD_MSG_VBUS_READY) {
			if (usbd_enable(ctx)) {
				LOG_ERR("Failed to enable device support");
			}
		}

		if (msg->type == USBD_MSG_VBUS_REMOVED) {
			if (usbd_disable(ctx)) {
				LOG_ERR("Failed to disable device support");
			}
		}
	}
}

static int enable_usb_device_next(void) {
	int err;

	usbd = usbd_init_device(msg_cb);
	if (usbd == NULL) {
		LOG_ERR("Failed to initialize USB device");
		return -ENODEV;
	}

	if (!usbd_can_detect_vbus(usbd)) {
		err = usbd_enable(usbd);
		if (err) {
			LOG_ERR("Failed to enable device support");
			return err;
		}
	}

	return 0;
}

static void parse_incoming_data(uint8_t *data, size_t len) {
	for (size_t i = 0; i < len; i++) {
		uint8_t byte = data[i];

		/* Look for PREFIX byte to start a new message */
		if (rx_index == 0) {
			if (byte == PREFIX) {
				rx_buffer[rx_index++] = byte;
			}
			continue;
		}

		/* Store byte in buffer */
		if (rx_index < RX_BUF_SIZE) {
			rx_buffer[rx_index++] = byte;
		} else {
			LOG_ERR("RX buffer overflow");
			rx_index = 0;
			continue;
		}

		/* Check if we have at least prefix + length + id + command */
		if (rx_index >= 4) {
			uint8_t expected_length = rx_buffer[1];
			/* Total message size = prefix(1) + length(1) + id(1) + command(1) + data(length) + crc(1) */
			size_t total_size = 4 + expected_length + 1;

			if (rx_index >= total_size) {
				/* We have a complete message, validate it */
				memcpy(&current_msg, rx_buffer, total_size);
				
				/* Extract CRC from data[length] position (where it's stored) */
				uint8_t received_crc = current_msg.data[current_msg.length];
				
				/* Calculate expected CRC */
				uint8_t calculated_crc = command_calculate_crc(&current_msg);
				
				if (received_crc == calculated_crc && current_msg.id == ID) {
					LOG_DBG("Valid message received, command: %d", current_msg.command);
					
					/* Process command using common command handler */
					command_handler_process(&current_msg);
				} else {
					LOG_WRN("Invalid message: CRC or ID mismatch (received: 0x%02X, calculated: 0x%02X)",
						received_crc, calculated_crc);
				}
				
				/* Reset for next message */
				rx_index = 0;
			}
		}
	}
}

static void process_received_data(void) {
	uint8_t buffer[64];
	int len;

	len = ring_buf_get(&ringbuf, buffer, sizeof(buffer));
	if (len > 0) {
		parse_incoming_data(buffer, len);
	}
}

static void interrupt_handler(const struct device *dev, void *user_data) {
	ARG_UNUSED(user_data);

	while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
		if (!rx_throttled && uart_irq_rx_ready(dev)) {
			int recv_len, rb_len;
			uint8_t buffer[64];
			size_t len = MIN(ring_buf_space_get(&ringbuf), sizeof(buffer));

			if (len == 0) {
				/* Throttle because ring buffer is full */
				uart_irq_rx_disable(dev);
				rx_throttled = true;
				continue;
			}

			recv_len = uart_fifo_read(dev, buffer, len);
			if (recv_len < 0) {
				LOG_ERR("Failed to read UART FIFO");
				recv_len = 0;
			};

			rb_len = ring_buf_put(&ringbuf, buffer, recv_len);
			if (rb_len > 0) {
				/* Process received data immediately */
				process_received_data();
			}
		}

		if (uart_irq_tx_ready(dev)) {
			uart_irq_tx_disable(dev);
			
			if (rx_throttled) {
				uart_irq_rx_enable(dev);
				rx_throttled = false;
			}
		}
	}
}

/**
 * @brief ZBUS listener callback for USB output messages
 * 
 * This listener is called automatically when a message is published to usb_output_chan.
 * It sends the message over USB. Any thread can publish to usb_output_chan to send data over USB.
 */
static void usb_output_zbus_handler(const struct zbus_channel *chan) {
	const struct usb_output_message *msg;
	int ret;

	/* Get message directly from channel (listener callback receives message) */
	msg = zbus_chan_const_msg(chan);
	if (msg == NULL) {
		LOG_ERR("Failed to get USB output message from channel");
		return;
	}

	/* Send the message over USB (usb_send_command is thread-safe) */
	ret = usb_send_command(&msg->cmd_msg);
	if (ret != 0) {
		LOG_ERR("Failed to send USB message: %d", ret);
	} else {
		adc_msg_sent_count++;
	}
}

/* ZBUS listener for USB output channel */
ZBUS_LISTENER_DEFINE(usb_output_listener, usb_output_zbus_handler);

int usb_init(void) {
	int err;
	int ret;

	while (!device_is_ready(uart_dev)) {
		k_msleep(100);
	}

	err = enable_usb_device_next();
	if (err) {
		return err;
	}

	ring_buf_init(&ringbuf, sizeof(ring_buffer), ring_buffer);

	/* Initialize USB send mutex */
	k_mutex_init(&usb_send_mutex);

	/* Wait 100ms for the host to do all settings */
	k_msleep(100);

	uart_irq_callback_set(uart_dev, interrupt_handler);
	/* Enable rx interrupts */
	uart_irq_rx_enable(uart_dev);

	/* Add USB output listener to channel */
	ret = zbus_chan_add_obs(&usb_output_chan, &usb_output_listener, K_MSEC(200));
	if (ret != 0) {
		LOG_ERR("Failed to add USB output listener: %d", ret);
		return ret;
	}

	LOG_INF("USB output listener registered");

	return 0;
}

const struct device *usb_get_uart_device(void) {
	return uart_dev;
}

int usb_send_command(struct command_message_t *msg) {
	int ret = 0;

	if (!device_is_ready(uart_dev)) {
		LOG_ERR("UART device not ready");
		return -ENODEV;
	}

	/* Acquire mutex for thread-safe sending */
	if (k_mutex_lock(&usb_send_mutex, K_FOREVER) != 0) {
		LOG_ERR("Failed to acquire USB send mutex");
		return -EAGAIN;
	}

	/* Calculate message size */
	size_t msg_size = 4 + msg->length + 1; /* prefix + length + id + command + data + crc */
	uint8_t *msg_bytes = (uint8_t *)msg;

	/* Send the message byte by byte
	 * Note: uart_poll_out blocks until the byte is sent, which can cause delays
	 * if the USB buffer is full. However, this ensures data integrity.
	 * For high-speed applications, consider using uart_tx() with callbacks.
	 */
	for (size_t i = 0; i < msg_size; i++) {
		uart_poll_out(uart_dev, msg_bytes[i]);
	}

	LOG_INF("Sent command: %d, length: %d, total size: %zu bytes", msg->command, msg->length, msg_size);
	LOG_HEXDUMP_INF(msg_bytes, msg_size, "Sent message bytes");

	k_mutex_unlock(&usb_send_mutex);
	return ret;
}

int usb_enqueue_adc_message(struct command_message_t *msg) {
	/* Deprecated: ADC messages now use zbus instead of message queue */
	/* This function is kept for backward compatibility but does nothing */
	ARG_UNUSED(msg);
	LOG_WRN("usb_enqueue_adc_message is deprecated, use zbus adc_data_chan instead");
	return 0;
}