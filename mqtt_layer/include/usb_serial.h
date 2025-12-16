#ifndef USB_SERIAL_H
#define USB_SERIAL_H

#include "command_message.h"
#include <stdbool.h>

typedef void (*usb_message_callback_t)(const struct command_message_t *msg);

int usb_serial_init(const char *port, int baud_rate, bool verbose);
void usb_serial_cleanup(void);
int usb_serial_send(const struct command_message_t *msg);
void usb_serial_set_callback(usb_message_callback_t callback);
void usb_serial_start_receive_thread(void);
void usb_serial_stop_receive_thread(void);

#endif

