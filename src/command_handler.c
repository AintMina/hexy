#include "command_handler.h"
#include "command_message.h"
#include "usb.h"
#include "zbus_message.h"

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
			// TODO: Handle JOINTS command
			LOG_INF("JOINTS command received");
			break;
		}

		case JOINTS_LEG_1:
		case JOINTS_LEG_2:
		case JOINTS_LEG_3:
		case JOINTS_LEG_4:
		case JOINTS_LEG_5:
		case JOINTS_LEG_6: {
			// TODO: Handle JOINTS_LEG_X commands
			uint8_t leg_num = msg->command - JOINTS_LEG_1 + 1;
			LOG_INF("JOINTS_LEG_%d command received", leg_num);
			break;
		}

		case LEGS_ADC: {
			// TODO: Handle LEGS_ADC command (read ADC for all legs)
			LOG_INF("LEGS_ADC command received");
			break;
		}

		case LEG_1_ADC:
		case LEG_2_ADC:
		case LEG_3_ADC:
		case LEG_4_ADC:
		case LEG_5_ADC:
		case LEG_6_ADC: {
			// TODO: Handle LEG_X_ADC commands
			uint8_t leg_num = msg->command - LEG_1_ADC + 1;
			LOG_INF("LEG_%d_ADC command received", leg_num);
			break;
		}

		case LEDS: {
			if (msg->length >= 1) {
				/* Support both formats:
				 * - Format 1 (bitmask): length=1, data[0] = bitmask (bit 0 = LED0, bit 1 = LED1)
				 * - Format 2 (individual): length=2, data[0] = LED ID, data[1] = value
				 */
				if (msg->length >= 2) {
					/* Format 2: Individual LED control */
					uint8_t led_id = msg->data[0];
					bool led_value = msg->data[1] != 0;
					
					struct leds_message leds_msg = {
						.led_id = led_id,
						.led_value = led_value
					};
					
					int ret = zbus_chan_pub(&leds_chan, &leds_msg, K_NO_WAIT);
					if (ret != 0) {
						LOG_ERR("Failed to publish LEDS message: %d", ret);
						return ret;
					}
					LOG_INF("LEDS command received: LED%d=%s", led_id, led_value ? "ON" : "OFF");
				} else {
					/* Format 1: Bitmask - publish separate messages for each LED */
					uint8_t bitmask = msg->data[0];
					
					/* Publish LED0 if bit 0 is set or cleared */
					struct leds_message leds_msg_0 = {
						.led_id = 0,
						.led_value = (bitmask & 0x01) != 0
					};
					int ret = zbus_chan_pub(&leds_chan, &leds_msg_0, K_NO_WAIT);
					if (ret != 0) {
						LOG_ERR("Failed to publish LED0 message: %d", ret);
					}
					
					/* Publish LED1 if bit 1 is set or cleared */
					struct leds_message leds_msg_1 = {
						.led_id = 1,
						.led_value = (bitmask & 0x02) != 0
					};
					ret = zbus_chan_pub(&leds_chan, &leds_msg_1, K_NO_WAIT);
					if (ret != 0) {
						LOG_ERR("Failed to publish LED1 message: %d", ret);
						return ret;
					}
					
					LOG_INF("LEDS command received (bitmask): LED0=%s, LED1=%s (value=0x%02X)",
						leds_msg_0.led_value ? "ON" : "OFF",
						leds_msg_1.led_value ? "ON" : "OFF", bitmask);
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
				
				int ret = zbus_chan_pub(&set_mode_chan, &set_mode_msg, K_NO_WAIT);
				if (ret != 0) {
					LOG_ERR("Failed to publish SET_MODE message: %d", ret);
					return ret;
				}
				
				LOG_INF("SET_MODE command received: mode=%d", mode);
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

		default: {
			LOG_WRN("Unknown command received: %d", msg->command);
			return -EINVAL;
		}
	}

	return 0;
}

