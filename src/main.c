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
#include "mode_handler.h"
#include "test_led_blink.h"
#include "adc_thread.h"
#include "servo_controller.h"
#include "zbus_message.h"
#include "shared_data.h"

#include <zephyr/zbus/zbus.h>

int main(void) {
	int ret;

	LOG_INF("Initializing Servo2350...");

	/* Initialize shared data module early (before other modules) */
	ret = shared_data_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize shared data: %d", ret);
		/* Continue anyway - shared data is critical but system may still function */
	} else {
		LOG_INF("Shared data module initialized");
	}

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

	/* Initialize mode handler */
	ret = mode_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize mode handler: %d", ret);
		/* Continue anyway - mode handler is important but system can still function */
	} else {
		LOG_INF("Mode handler initialized");
	}

	/* Initialize test LED blink module */
	ret = test_led_blink_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize test LED blink: %d", ret);
		/* Continue anyway - test module is not critical */
	} else {
		LOG_INF("Test LED blink module initialized");
	}

	/* Initialize ADC thread module */
	ret = adc_thread_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize ADC thread: %d", ret);
		/* Continue anyway - ADC thread is not critical */
	} else {
		LOG_INF("ADC thread module initialized");
	}

	/* Initialize servo controller module (this also initializes shared_data) */
	ret = servo_controller_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize servo controller: %d", ret);
		/* Continue anyway - servo controller is not critical */
	} else {
		LOG_INF("Servo controller module initialized");
	}

	LOG_INF("Initialization complete");
	
	while (1) {
		
		k_msleep(500);  /* Blink every 500ms */
	}

	return 0;
}
