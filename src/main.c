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
#include "led.h"
#include "zbus_message.h"

#include <zephyr/zbus/zbus.h>

int main(void) {
	int ret;

	LOG_INF("Initializing Servo2350...");

	/* Initialize LED driver */
	ret = led_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize LED driver: %d", ret);
		/* Continue anyway - LEDs are not critical */
	} else {
		LOG_INF("LED driver initialized");
	}

	/* Initialize USB */
	ret = usb_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize USB: %d", ret);
		/* Retry USB initialization */
		while (ret != 0) {
			k_msleep(100);
			ret = usb_init();
		}
	}
	LOG_INF("USB initialized");

	LOG_INF("Initialization complete");

	/* Main loop - blink LED1 via ZBUS */
	LOG_INF("Starting LED1 blink test via ZBUS");
	bool led1_state = false;
	
	while (1) {
		// struct leds_message leds_msg;
		
		// /* Toggle LED1 */
		// led1_state = !led1_state;
		// leds_msg.led_id = 1;        /* LED1 */
		// leds_msg.led_value = led1_state;  /* Toggle state */
		
		// /* Publish LED message via ZBUS */
		// ret = zbus_chan_pub(&leds_chan, &leds_msg, K_MSEC(100));
		// if (ret != 0) {
		// 	LOG_ERR("Failed to publish LED message: %d", ret);
		// } else {
		// 	LOG_DBG("Published LED message: LED%d=%s", 
		// 		leds_msg.led_id, leds_msg.led_value ? "ON" : "OFF");
		// }
		
		k_msleep(500);  /* Blink every 500ms */
	}

	return 0;
}
