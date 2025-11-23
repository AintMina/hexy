#include "usb.h"
#include "command_handler.h"

#include <usbd_init.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(usb_comm, LOG_LEVEL_INF);

const struct device *const uart_dev = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);

#define RING_BUF_SIZE 1024
#define RX_BUF_SIZE 256
/* Increase queue size to handle bursts: 100 messages = ~1 second at 10ms interval */
#define ADC_MSG_QUEUE_SIZE 100

static uint8_t ring_buffer[RING_BUF_SIZE];
static struct ring_buf ringbuf;
static bool rx_throttled;
static struct usbd_context *usbd;

/* Thread-safe message queue for ADC messages */
K_MSGQ_DEFINE(adc_msg_queue, sizeof(struct command_message_t), ADC_MSG_QUEUE_SIZE, 4);

/* Statistics for dropped messages */
static uint32_t adc_msg_dropped_count = 0;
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

/* USB writer thread stack and control block */
#define USB_WRITER_STACK_SIZE 1024
K_THREAD_STACK_DEFINE(usb_writer_stack, USB_WRITER_STACK_SIZE);
static struct k_thread usb_writer_thread_data;
static k_tid_t usb_writer_thread_id = NULL;

/**
 * @brief USB writer thread entry point
 * 
 * This thread processes ADC messages from the queue and sends them over USB.
 */
static void usb_writer_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	LOG_INF("USB writer thread started");

	struct command_message_t msg;

	while (1) {
		/* Wait for a message from the queue */
		if (k_msgq_get(&adc_msg_queue, &msg, K_FOREVER) == 0) {
			/* Send the message over USB (usb_send_command is thread-safe) */
			int ret = usb_send_command(&msg);
			if (ret == 0) {
				adc_msg_sent_count++;
			} else {
				LOG_ERR("Failed to send ADC message: %d", ret);
			}
		}
	}
}

int usb_init(void) {
	int err;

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

	/* Create USB writer thread */
	/* Priority 7 (higher than ADC thread priority 6) to ensure USB sending doesn't get starved */
	usb_writer_thread_id = k_thread_create(
		&usb_writer_thread_data,
		usb_writer_stack,
		K_THREAD_STACK_SIZEOF(usb_writer_stack),
		usb_writer_thread_entry,
		NULL, NULL, NULL,
		7,  /* Priority 7 - higher than ADC thread */
		0,
		K_NO_WAIT
	);

	if (usb_writer_thread_id == NULL) {
		LOG_ERR("Failed to create USB writer thread");
		return -ENOMEM;
	}

	LOG_INF("USB writer thread created");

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

	LOG_DBG("Sent command: %d, length: %d", msg->command, msg->length);

	k_mutex_unlock(&usb_send_mutex);
	return ret;
}

int usb_enqueue_adc_message(struct command_message_t *msg) {
	/* Try to put message in queue (non-blocking) */
	int ret = k_msgq_put(&adc_msg_queue, msg, K_NO_WAIT);
	if (ret != 0) {
		if (ret == -EAGAIN) {
			adc_msg_dropped_count++;
			/* Only log warning every 10th dropped message to avoid log spam */
			if (adc_msg_dropped_count % 10 == 1) {
				LOG_WRN("ADC message queue full, dropped %u messages (sent: %u)",
					adc_msg_dropped_count, adc_msg_sent_count);
			}
		} else {
			LOG_ERR("Failed to enqueue ADC message: %d", ret);
		}
		return ret;
	}
	return 0;
}