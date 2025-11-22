/*

     (1)               (6)
       \               /
        \             /
         \           /
          *---(F)---*
         /           \
        /             \
       /               \
(2)---*                 *---(5)
       \               /
        \             /
         \           /
          *---(B)---*
         /           \
        /             \
       /               \
     (3)               (4)

*/

#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#include "usb.h"
#include "command_message.h"

int main(void) {

	while (!usb_init()) {
		k_msleep(100);
	}
    
    // Send a command example
    struct command_message_t response;
    uint8_t data[32] = {42};
    command_create_message(&response, 2, VOLTAGE, data);
	
	while(1) {
		usb_send_command(&response);
		k_msleep(1000);
	}

	return 0;
}
