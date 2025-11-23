#ifndef USB_H
#define USB_H

#include <zephyr/device.h>
#include "command_message.h"

/**
 * @brief Initialize and enable USB CDC ACM device
 * 
 * @return 0 on success, negative error code on failure
 */
int usb_init(void);

/**
 * @brief Send a command message over USB
 * 
 * @param msg Pointer to the command message to send
 * @return 0 on success, negative error code on failure
 */
int usb_send_command(struct command_message_t *msg);

/**
 * @brief Get the USB CDC ACM UART device
 * 
 * @return Pointer to the UART device
 */
const struct device *usb_get_uart_device(void);

/**
 * @brief Enqueue an ADC message to be sent over USB
 * 
 * This function is thread-safe and can be called from any thread.
 * The message will be sent by the USB writer thread.
 * 
 * @param msg Pointer to the command message to enqueue
 * @return 0 on success, negative error code on failure
 */
int usb_enqueue_adc_message(struct command_message_t *msg);

#endif /* USB_H */