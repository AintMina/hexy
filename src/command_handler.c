#include "command_handler.h"
#include "command_message.h"
#include "usb.h"
#include "zbus_message.h"
#include "adc_thread.h"
#include "servo_controller.h"
#include "shared_data.h"

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>
#include <string.h>

LOG_MODULE_REGISTER(command_handler, LOG_LEVEL_INF);

/**
 * @brief Process a received command message
 * 
 * This function handles incoming command messages by parsing the command
 * type and executing the appropriate handler for each command.
 * 
 * @param msg Pointer to the received command message
 * @return 0 on success, negative error code on failure
 */
int command_handler_process(struct command_message_t *msg) {
	if (msg == NULL) {
		LOG_ERR("Received NULL message pointer");
		return -EINVAL;
	}

	LOG_DBG("Processing command: %d, length: %d", msg->command, msg->length);

	switch (msg->command) {
		case COMMAND_ERROR: {
			LOG_WRN("Received COMMAND_ERROR");
			// TODO: Handle error command
			break;
		}

		case LEG_1_XYZ: {
			// TODO: Handle LEG_1_XYZ command
			// Example: Extract x, y, z coordinates from msg->data
			LOG_INF("LEG_1_XYZ command received");
			break;
		}

		case LEG_2_XYZ: {
			// TODO: Handle LEG_2_XYZ command
			LOG_INF("LEG_2_XYZ command received");
			break;
		}

		case LEG_3_XYZ: {
			// TODO: Handle LEG_3_XYZ command
			LOG_INF("LEG_3_XYZ command received");
			break;
		}

		case LEG_4_XYZ: {
			// TODO: Handle LEG_4_XYZ command
			LOG_INF("LEG_4_XYZ command received");
			break;
		}

		case LEG_5_XYZ: {
			// TODO: Handle LEG_5_XYZ command
			LOG_INF("LEG_5_XYZ command received");
			break;
		}

		case LEG_6_XYZ: {
			// TODO: Handle LEG_6_XYZ command
			LOG_INF("LEG_6_XYZ command received");
			break;
		}

		case MOVE: {
			// TODO: Handle MOVE command
			LOG_INF("MOVE command received");
			break;
		}

		case MOVE_X: {
			// TODO: Handle MOVE_X command
			LOG_INF("MOVE_X command received");
			break;
		}

		case MOVE_Y: {
			// TODO: Handle MOVE_Y command
			LOG_INF("MOVE_Y command received");
			break;
		}

		case MOVE_Z: {
			// TODO: Handle MOVE_Z command
			LOG_INF("MOVE_Z command received");
			break;
		}

		case MOVE_ROTATION: {
			// TODO: Handle MOVE_ROTATION command
			LOG_INF("MOVE_ROTATION command received");
			break;
		}

		case JOINTS: {
			/* JOINTS command: Set all 18 servo angles in radians
			 * Format: data contains 18 floats (4 bytes each) = 72 bytes total
			 * Angles are in radians, 0 = center position
			 * Write to shared data structure, then notify servo controller via zbus
			 */
			if (msg->length >= (NUM_SERVO_CHANNELS * sizeof(float))) {
				float angles[NUM_SERVO_CHANNELS];
				
				/* Copy float data from command message */
				memcpy(angles, msg->data, NUM_SERVO_CHANNELS * sizeof(float));
				
				/* Write to shared data structure */
				int ret = shared_data_set_servo_angles(angles);
				if (ret != 0) {
					LOG_ERR("Failed to set all angles: %d", ret);
					return ret;
				}
				
				/* Notify servo controller which servos to update (all 18 servos) */
				struct servo_update_message update_msg = {
					.servo_mask = 0x3FFFF  /* All 18 bits set (0x3FFFF = bits 0-17) */
				};
				zbus_chan_pub(&servo_update_chan, &update_msg, K_NO_WAIT);
				
				LOG_DBG("JOINTS command received: %d angles", NUM_SERVO_CHANNELS);
			} else {
				LOG_WRN("JOINTS command received with insufficient data (need %d bytes, got %d)",
					NUM_SERVO_CHANNELS * sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case JOINTS_LEG_1:
		case JOINTS_LEG_2:
		case JOINTS_LEG_3:
		case JOINTS_LEG_4:
		case JOINTS_LEG_5:
		case JOINTS_LEG_6: {
			/* JOINTS_LEG_X command: Set 3 servo angles for a leg
			 * Format: data contains 3 floats (4 bytes each) = 12 bytes total
			 * Angles are in radians, 0 = center position
			 * Leg numbers: 1-6 (convert to 0-5 for internal use)
			 * Write to shared data structure
			 */
			uint8_t leg_num = msg->command - JOINTS_LEG_1;  /* 0-5 */
			
			if (msg->length >= (3 * sizeof(float))) {
				float angles[3];
				
				/* Copy float data from command message */
				memcpy(angles, msg->data, 3 * sizeof(float));
				
				/* Write to shared data structure */
				int ret = shared_data_set_leg_angles(leg_num, angles);
				if (ret != 0) {
					LOG_ERR("Failed to set leg %d angles: %d", leg_num + 1, ret);
					return ret;
				}
				
				/* Notify servo controller which servos to update (3 servos for this leg) */
				struct servo_update_message update_msg = {
					.servo_mask = (0x7U << (leg_num * 3))  /* 3 bits set for leg's servos */
				};
				zbus_chan_pub(&servo_update_chan, &update_msg, K_NO_WAIT);
				
				LOG_DBG("JOINTS_LEG_%d command received", leg_num + 1);
			} else {
				LOG_WRN("JOINTS_LEG_%d command received with insufficient data (need %d bytes, got %d)",
					leg_num + 1, 3 * sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case LEGS_ADC: {
			/* LEGS_ADC command: Enable/disable ADC thread
			 * Format: data[0] = enable flag (0 = disable, non-zero = enable)
			 */
			if (msg->length >= 1) {
				uint8_t enable_flag = msg->data[0];
				
				if (enable_flag != 0) {
					adc_thread_enable();
				} else {
					adc_thread_disable();
				}
			} else {
				/* No data provided - toggle current state */
				if (adc_thread_is_enabled()) {
					adc_thread_disable();
				} else {
					adc_thread_enable();
				}
			}
			break;
		}

		case LEDS: {
			if (msg->length >= 1) {
				if (msg->length >= 2) {
					uint8_t led_id = msg->data[0];
					bool led_value = msg->data[1] != 0;
					
					struct leds_message leds_msg = {
						.led_id = led_id,
						.led_value = led_value
					};
					
					zbus_chan_pub(&leds_chan, &leds_msg, K_NO_WAIT);
				}
			} else {
				LOG_WRN("LEDS command received with insufficient data");
			}
			break;
		}

		case VOLTAGE: {
			// TODO: Handle VOLTAGE command (read voltage sensor)
			LOG_INF("VOLTAGE command received");
			// Example response:
			// struct command_message_t response;
			// uint8_t voltage_data[4];
			// // ... populate voltage_data with voltage reading ...
			// command_create_message(&response, 4, VOLTAGE, voltage_data);
			// usb_send_command(&response);
			break;
		}

		case CURRENT: {
			// TODO: Handle CURRENT command (read current sensor)
			LOG_INF("CURRENT command received");
			break;
		}

		case SET_MODE: {
			if (msg->length >= 1) {
				uint8_t mode = msg->data[0];
				
				/* Validate mode is within valid range */
				if (mode >= MODE_NR_MODES) {
					LOG_ERR("Invalid mode received: %d (max: %d)", mode, MODE_NR_MODES - 1);
					return -EINVAL;
				}
				
				/* Publish mode change to ZBUS */
				struct set_mode_message set_mode_msg = {
					.mode = mode
				};
				
				zbus_chan_pub(&set_mode_chan, &set_mode_msg, K_NO_WAIT);
			} else {
				LOG_WRN("SET_MODE command received with insufficient data");
				return -EINVAL;
			}
			break;
		}

		case ENABLE_LEG: {
			// TODO: Handle ENABLE_LEG command
			LOG_INF("ENABLE_LEG command received");
			break;
		}
		
		case SET_LEG_SERVO_OFFSETS: {
			// TODO: Handle SET_LEG_SERVO_OFFSETS command
			if (msg->length >= 1) {
				uint8_t leg_num = msg->data[0];
				LOG_INF("SET_LEG_SERVO_OFFSETS command received: leg=%d", leg_num);
			}
			break;
		}

		case GET_LEG_SERVO_SETTINGS: {
			// TODO: Handle GET_LEG_SERVO_SETTINGS command
			if (msg->length >= 1) {
				uint8_t leg_num = msg->data[0];
				LOG_INF("GET_LEG_SERVO_SETTINGS command received: leg=%d", leg_num);
				// Example response:
				// struct command_message_t response;
				// uint8_t settings_data[12]; // 3 floats * 4 bytes
				// // ... populate settings_data with servo settings ...
				// command_create_message(&response, 12, GET_LEG_SERVO_SETTINGS, settings_data);
				// usb_send_command(&response);
			}
			break;
		}

		case SAVE_SERVO_SETTINGS: {
			// TODO: Handle SAVE_SERVO_SETTINGS command
			LOG_INF("SAVE_SERVO_SETTINGS command received");
			break;
		}

		case SET_ADC_INTERVAL: {
			if (msg->length >= 4) {
				/* Extract uint32_t interval from data (little-endian) */
				uint32_t interval_ms = 0;
				interval_ms |= ((uint32_t)msg->data[0]) << 0;
				interval_ms |= ((uint32_t)msg->data[1]) << 8;
				interval_ms |= ((uint32_t)msg->data[2]) << 16;
				interval_ms |= ((uint32_t)msg->data[3]) << 24;
				
				struct set_adc_interval_message interval_msg = {
					.interval_ms = interval_ms
				};
				
				zbus_chan_pub(&set_adc_interval_chan, &interval_msg, K_NO_WAIT);
			} else {
				LOG_WRN("SET_ADC_INTERVAL command received with insufficient data (need 4 bytes, got %d)", msg->length);
				return -EINVAL;
			}
			break;
		}

		case SET_ADC_AVERAGE_COUNT: {
			if (msg->length >= 1) {
				uint8_t count = msg->data[0];
				
				struct set_adc_average_count_message count_msg = {
					.count = count
				};
				
				zbus_chan_pub(&set_adc_average_count_chan, &count_msg, K_NO_WAIT);
			} else {
				LOG_WRN("SET_ADC_AVERAGE_COUNT command received with insufficient data");
				return -EINVAL;
			}
			break;
		}

		case SET_ADC_USB_LOG: {
			if (msg->length >= 1) {
				bool enable = msg->data[0] != 0;
				
				struct set_adc_usb_log_message usb_log_msg = {
					.enable = enable
				};
				
				zbus_chan_pub(&set_adc_usb_log_chan, &usb_log_msg, K_NO_WAIT);
			} else {
				LOG_WRN("SET_ADC_USB_LOG command received with insufficient data");
				return -EINVAL;
			}
			break;
		}

		case ENABLE_SERVO_CONTROLLER: {
			if (msg->length >= 1) {
				bool enable = msg->data[0] != 0;
				
				struct ENABLE_SERVO_CONTROLLER_message servo_controller_msg = {
					.enable = enable
				};
				
				zbus_chan_pub(&ENABLE_SERVO_CONTROLLER_chan, &servo_controller_msg, K_NO_WAIT);
				LOG_INF("ENABLE_SERVO_CONTROLLER command received: %s", enable ? "enable" : "disable");
			} else {
				/* No data provided - toggle current state */
				if (servo_controller_is_enabled()) {
					struct ENABLE_SERVO_CONTROLLER_message servo_controller_msg = {
						.enable = false
					};
					zbus_chan_pub(&ENABLE_SERVO_CONTROLLER_chan, &servo_controller_msg, K_NO_WAIT);
				} else {
					struct ENABLE_SERVO_CONTROLLER_message servo_controller_msg = {
						.enable = true
					};
					zbus_chan_pub(&ENABLE_SERVO_CONTROLLER_chan, &servo_controller_msg, K_NO_WAIT);
				}
			}
			break;
		}

		default: {
			LOG_WRN("Unknown command received: %d", msg->command);
			return -EINVAL;
		}
	}

	return 0;
}

