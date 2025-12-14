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
#include "adc_thread.h"
#include "imu_thread.h"
#include "servo_controller.h"
#include "kinematics_thread.h"
#include "gait_thread.h"
#include "zbus_message.h"
#include "device_settings.h"
#include "robot_data.h"
#include "dma_logger.h"
#include "gait.h"


#include <zephyr/zbus/zbus.h>

int main(void) {
	int ret;

	LOG_INF("Initializing Servo2350...");

	/* Initialize shared data module early (before other modules) */
	ret = device_settings_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize shared data: %d", ret);
		/* Continue anyway - shared data is critical but system may still function */
	} else {
		LOG_INF("Shared data module initialized");
	}

	/* Initialize robot data module early (before other modules) */
	ret = robot_data_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize robot data: %d", ret);
		/* Continue anyway - robot data is critical but system may still function */
	} else {
		LOG_INF("Robot data module initialized");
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

	/* Initialize ADC thread module */
	ret = adc_thread_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize ADC thread: %d", ret);
		/* Continue anyway - ADC thread is not critical */
	} else {
		LOG_INF("ADC thread module initialized");
	}

	/* Initialize servo controller module (this also initializes device_settings) */
	ret = servo_controller_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize servo controller: %d", ret);
		/* Continue anyway - servo controller is not critical */
	} else {
		LOG_INF("Servo controller module initialized");
	}

	/* Initialize kinematics thread module */
	ret = kinematics_thread_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize kinematics thread: %d", ret);
		/* Continue anyway - kinematics thread is not critical */
	} else {
		LOG_INF("Kinematics thread module initialized");
		/* Enable kinematics thread so it's ready to process updates */
		ret = kinematics_thread_enable();
		if (ret != 0) {
			LOG_ERR("Failed to enable kinematics thread: %d", ret);
		} else {
			LOG_INF("Kinematics thread enabled");
		}
	}

	/* Initialize gait thread module */
	ret = gait_thread_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize gait thread: %d", ret);
		/* Continue anyway - gait thread is not critical */
	} else {
		LOG_INF("Gait thread module initialized");
		
		/* Load default gait from device_settings */
		uint8_t default_gait;
		ret = device_settings_get_default_gait(&default_gait);
		if (ret == 0) {
			ret = robot_data_set_gait_selection((enum gait_type_e)default_gait);
			if (ret == 0) {
				LOG_INF("Default gait loaded: %d", default_gait);
			} else {
				LOG_WRN("Failed to set default gait: %d", ret);
			}
		} else {
			LOG_WRN("Failed to get default gait from settings: %d", ret);
		}
	}

	/* Initialize DMA logger module */
	ret = dma_logger_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize DMA logger: %d", ret);
		/* Continue anyway - DMA logger is not critical */
	} else {
		LOG_INF("DMA logger module initialized");
	}

	/* Initialize IMU thread module */
	ret = imu_thread_init();
	if (ret != 0) {
		LOG_ERR("Failed to initialize IMU thread: %d", ret);
		/* Continue anyway - IMU thread is not critical */
	} else {
		LOG_INF("IMU thread module initialized");
	}

	LOG_INF("Initialization complete");
	
	while (1) {
		
		k_msleep(500);  /* Blink every 500ms */
	}

	return 0;
}
