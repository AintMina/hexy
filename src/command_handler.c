#include "command_handler.h"
#include "command_message.h"
#include "zbus_message.h"
#include "adc_thread.h"
#include "imu_thread.h"
#include "servo_controller.h"
#include "device_settings.h"
#include "robot_data.h"
#include "dma_logger.h"
#include "usb.h"
#include "gait.h"
#include "gait_thread.h"


#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/sys/reboot.h>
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

		case LEGS_XYZ: {
			/* LEGS_XYZ command: Set all 6 leg end-effector positions (X, Y, Z)
			 * Format: data contains 18 floats (4 bytes each) = 72 bytes total
			 * Order: [leg0_x, leg0_y, leg0_z, leg1_x, leg1_y, leg1_z, ..., leg5_z]
			 * Write to robot_data, then publish kinematics update via zbus
			 */
			if (msg->length >= (NUM_LEGS * 3 * sizeof(float))) {
				float positions[NUM_LEGS][3];
				
				/* Copy float data from command message */
				memcpy(positions, msg->data, NUM_LEGS * 3 * sizeof(float));
				
				/* Write to robot_data */
				int ret = robot_data_set_all_leg_positions(positions);
				if (ret != 0) {
					LOG_ERR("Failed to set all leg positions: %d", ret);
					return ret;
				}
				
				/* Publish kinematics update notification for all legs */
				struct kinematics_update_message kinematics_msg = {
					.leg_mask = (1U << NUM_LEGS) - 1  /* All 6 legs */
				};
				zbus_chan_pub(&kinematics_update_chan, &kinematics_msg, K_NO_WAIT);
				
				LOG_DBG("LEGS_XYZ command received: %d leg positions", NUM_LEGS);
			} else {
				LOG_WRN("LEGS_XYZ command received with insufficient data (need %d bytes, got %d)",
					NUM_LEGS * 3 * sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case LEG_1_XYZ:
		case LEG_2_XYZ:
		case LEG_3_XYZ:
		case LEG_4_XYZ:
		case LEG_5_XYZ:
		case LEG_6_XYZ: {
			/* LEG_X_XYZ command: Set leg end-effector position (X, Y, Z)
			 * Format: data contains 3 floats (4 bytes each) = 12 bytes total
			 * Leg numbers: 1-6 (convert to 0-5 for internal use)
			 * Write to robot_data, then publish kinematics update via zbus
			 */
			uint8_t leg_num = msg->command - LEG_1_XYZ;  /* 0-5 */
			
			if (msg->length >= (3 * sizeof(float))) {
				float position[3];
				
				/* Copy float data from command message */
				memcpy(position, msg->data, 3 * sizeof(float));
				
				/* Write to robot_data */
				int ret = robot_data_set_leg_position(leg_num, position);
				if (ret != 0) {
					LOG_ERR("Failed to set leg %d position: %d", leg_num + 1, ret);
					return ret;
				}
				
				/* Publish kinematics update notification for this leg */
				struct kinematics_update_message kinematics_msg = {
					.leg_mask = (1U << leg_num)
				};
				zbus_chan_pub(&kinematics_update_chan, &kinematics_msg, K_NO_WAIT);
				
				LOG_DBG("LEG_%d_XYZ command received: [%.3f, %.3f, %.3f]", 
					leg_num + 1, position[0], position[1], position[2]);
			} else {
				LOG_WRN("LEG_%d_XYZ command received with insufficient data (need %d bytes, got %d)",
					leg_num + 1, 3 * sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case MOVE: {
			/* MOVE command: Add to acceleration (X, Y) and set rotation
			 * Format: data contains 6 floats (4 bytes each) = 24 bytes total
			 * Order: [accel_x, accel_y, accel_z, rot_x, rot_y, rot_z]
			 * Note: Only accel_x and accel_y are added to acceleration, accel_z and rotation are set directly
			 */
			if (msg->length >= (6 * sizeof(float))) {
				float delta_position[6];
				
				/* Copy float data from command message */
				memcpy(delta_position, msg->data, 6 * sizeof(float));
				
				/* Add acceleration X and Y to robot_data */
				float acceleration[2] = {delta_position[0], delta_position[1]};
				int ret = robot_data_add_acceleration(acceleration);
				if (ret != 0) {
					LOG_ERR("Failed to add acceleration: %d", ret);
					return ret;
				}
				
				/* Set rotation and Z acceleration in robot_delta_position */
				ret = robot_data_set_robot_delta_position_full(delta_position);
				if (ret != 0) {
					LOG_ERR("Failed to set robot delta position: %d", ret);
					return ret;
				}
				
				LOG_DBG("MOVE command received: accel=[%.3f, %.3f, %.3f], rot=[%.3f, %.3f, %.3f]",
					delta_position[0], delta_position[1], delta_position[2],
					delta_position[3], delta_position[4], delta_position[5]);
			} else {
				LOG_WRN("MOVE command received with insufficient data (need %d bytes, got %d)",
					6 * sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case MOVE_X: {
			/* MOVE_X command: Add to acceleration X
			 * Format: data contains 1 float (4 bytes)
			 */
			if (msg->length >= sizeof(float)) {
				float accel_x;
				
				/* Copy float data from command message */
				memcpy(&accel_x, msg->data, sizeof(float));
				
				/* Add to acceleration X */
				float acceleration[2] = {accel_x, 0.0f};
				int ret = robot_data_add_acceleration(acceleration);
				if (ret != 0) {
					LOG_ERR("Failed to add acceleration: %d", ret);
					return ret;
				}
				
				/* Also update robot_delta_position for compatibility */
				float delta_position[6];
				ret = robot_data_get_robot_delta_position_full(delta_position);
				if (ret == 0) {
					delta_position[0] += accel_x;
					ret = robot_data_set_robot_delta_position_full(delta_position);
					if (ret != 0) {
						LOG_ERR("Failed to set robot delta position: %d", ret);
						return ret;
					}
				}
				
				LOG_DBG("MOVE_X command received: accel_x=%.3f", accel_x);
			} else {
				LOG_WRN("MOVE_X command received with insufficient data (need %d bytes, got %d)",
					sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case MOVE_Y: {
			/* MOVE_Y command: Add to acceleration Y
			 * Format: data contains 1 float (4 bytes)
			 */
			if (msg->length >= sizeof(float)) {
				float accel_y;
				
				/* Copy float data from command message */
				memcpy(&accel_y, msg->data, sizeof(float));
				
				/* Add to acceleration Y */
				float acceleration[2] = {0.0f, accel_y};
				int ret = robot_data_add_acceleration(acceleration);
				if (ret != 0) {
					LOG_ERR("Failed to add acceleration: %d", ret);
					return ret;
				}
				
				/* Also update robot_delta_position for compatibility */
				float delta_position[6];
				ret = robot_data_get_robot_delta_position_full(delta_position);
				if (ret == 0) {
					delta_position[1] += accel_y;
					ret = robot_data_set_robot_delta_position_full(delta_position);
					if (ret != 0) {
						LOG_ERR("Failed to set robot delta position: %d", ret);
						return ret;
					}
				}
				
				LOG_DBG("MOVE_Y command received: accel_y=%.3f", accel_y);
			} else {
				LOG_WRN("MOVE_Y command received with insufficient data (need %d bytes, got %d)",
					sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case MOVE_Z: {
			/* MOVE_Z command: Set acceleration Z only
			 * Format: data contains 1 float (4 bytes)
			 */
			if (msg->length >= sizeof(float)) {
				float accel_z;
				
				/* Copy float data from command message */
				memcpy(&accel_z, msg->data, sizeof(float));
				
				/* Get current values, update Z, then set back */
				float delta_position[6];
				int ret = robot_data_get_robot_delta_position_full(delta_position);
				if (ret == 0) {
					/* Update acceleration Z */
					delta_position[2] = accel_z;
					
					/* Set back */
					ret = robot_data_set_robot_delta_position_full(delta_position);
					if (ret != 0) {
						LOG_ERR("Failed to set robot delta position: %d", ret);
						return ret;
					}
					
					LOG_DBG("MOVE_Z command received: accel_z=%.3f", accel_z);
				} else {
					LOG_ERR("Failed to get robot delta position: %d", ret);
					return ret;
				}
			} else {
				LOG_WRN("MOVE_Z command received with insufficient data (need %d bytes, got %d)",
					sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case MOVE_ROTATION: {
			/* MOVE_ROTATION command: Set all 3 rotation elements
			 * Format: data contains 3 floats (4 bytes each) = 12 bytes total
			 * Order: [rot_x, rot_y, rot_z]
			 */
			if (msg->length >= (3 * sizeof(float))) {
				float rotation[3];
				
				/* Copy float data from command message */
				memcpy(rotation, msg->data, 3 * sizeof(float));
				
				/* Get current acceleration values, update rotation, then set back */
				float delta_position[6];
				int ret = robot_data_get_robot_delta_position_full(delta_position);
				if (ret == 0) {
					/* Update rotation values (elements 3-5) */
					delta_position[3] = rotation[0];
					delta_position[4] = rotation[1];
					delta_position[5] = rotation[2];
					
					/* Set back */
					ret = robot_data_set_robot_delta_position_full(delta_position);
					if (ret != 0) {
						LOG_ERR("Failed to set robot delta position: %d", ret);
						return ret;
					}
					
					LOG_DBG("MOVE_ROTATION command received: rot=[%.3f, %.3f, %.3f]",
						rotation[0], rotation[1], rotation[2]);
				} else {
					LOG_ERR("Failed to get robot delta position: %d", ret);
					return ret;
				}
			} else {
				LOG_WRN("MOVE_ROTATION command received with insufficient data (need %d bytes, got %d)",
					3 * sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case JOINTS: {
			/* JOINTS command: Set all 18 servo angles in radians
			 * Format: data contains 18 floats (4 bytes each) = 72 bytes total
			 * Angles are in radians, 0 = center position
			 * Write to robot_data, then publish update mask via zbus
			 */
			if (msg->length >= (NUM_SERVO_CHANNELS * sizeof(float))) {
				float angles[NUM_SERVO_CHANNELS];
				
				/* Copy float data from command message */
				memcpy(angles, msg->data, NUM_SERVO_CHANNELS * sizeof(float));
				
				/* Write to robot_data */
				int ret = robot_data_set_all_servo_angles(angles);
				if (ret != 0) {
					LOG_ERR("Failed to set all angles: %d", ret);
					return ret;
				}
				
				/* Publish update mask to minimize zbus traffic */
				uint32_t all_servos_mask = (1U << NUM_SERVO_CHANNELS) - 1;
				struct servo_update_message update_msg = {
					.servo_mask = all_servos_mask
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
			 * Write to robot_data, then publish update mask via zbus
			 */
			uint8_t leg_num = msg->command - JOINTS_LEG_1;  /* 0-5 */
			
			if (msg->length >= (3 * sizeof(float))) {
				float angles[3];
				
				/* Copy float data from command message */
				memcpy(angles, msg->data, 3 * sizeof(float));
				
				/* Write to robot_data */
				int ret = robot_data_set_leg_servo_angles(leg_num, angles);
				if (ret != 0) {
					LOG_ERR("Failed to set leg %d angles: %d", leg_num + 1, ret);
					return ret;
				}
				
				/* Publish update mask for this leg's servos */
				uint8_t base_channel = leg_num * 3;
				uint32_t leg_mask = (1U << (base_channel + 0)) | (1U << (base_channel + 1)) | (1U << (base_channel + 2));
				struct servo_update_message update_msg = {
					.servo_mask = leg_mask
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
				if (msg->length == 1) {
					/* Bitfield format: data[0] is bitmask
					 * bit 0 = LED0, bit 1 = LED1
					 * 0x01 = LED0 on, 0x02 = LED1 on, 0x03 = both on, 0x00 = both off
					 */
					uint8_t bitfield = msg->data[0];
					
					/* Update LED0 (bit 0) */
					struct leds_message leds_msg0 = {
						.led_id = 0,
						.led_value = (bitfield & 0x01) != 0
					};
					zbus_chan_pub(&leds_chan, &leds_msg0, K_NO_WAIT);
					
					/* Update LED1 (bit 1) */
					struct leds_message leds_msg1 = {
						.led_id = 1,
						.led_value = (bitfield & 0x02) != 0
					};
					zbus_chan_pub(&leds_chan, &leds_msg1, K_NO_WAIT);
				} else if (msg->length >= 2) {
					/* Individual LED format: data[0] = led_id, data[1] = led_value */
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

		case ENABLE_LEG: {
			// TODO: Handle ENABLE_LEG command
			LOG_INF("ENABLE_LEG command received");
			break;
		}
		
		case SET_SERVO_OFFSETS: {
			/* Format: [servo_channel (1 byte)] [count (1 byte)] [offsets (count * 4 bytes)] */
			if (msg->length >= 2) {
				uint8_t servo_channel = msg->data[0];
				uint8_t count = msg->data[1];
				
				if (count == 0 || count > 18) {
					LOG_ERR("Invalid offset count: %d (must be 1-18)", count);
					return -EINVAL;
				}
				
				if (msg->length < (2 + count * 4)) {
					LOG_ERR("Insufficient data for %d offsets (need %d bytes, got %d)", 
					        count, 2 + count * 4, msg->length);
					return -EINVAL;
				}
				
				float offsets[18];
				memcpy(offsets, &msg->data[2], count * sizeof(float));
				
				int ret;
				if (servo_channel == 0xFF && count == 18) {
					/* Set all 18 servo offsets */
					ret = robot_data_set_all_servo_offsets(offsets);
					if (ret == 0) {
						LOG_INF("SET_SERVO_OFFSETS: Set all 18 servo offsets");
					}
				} else if (servo_channel < 18 && count == 1) {
					/* Set single servo offset */
					ret = robot_data_set_servo_offset(servo_channel, offsets[0]);
					if (ret == 0) {
						LOG_INF("SET_SERVO_OFFSETS: Set servo %d offset to %.4f", servo_channel, offsets[0]);
					}
				} else if (servo_channel < 18 && count == 3 && (servo_channel % 3) == 0) {
					/* Set leg offsets (3 servos starting at servo_channel) */
					uint8_t leg_num = servo_channel / 3;
					ret = robot_data_set_leg_servo_offsets(leg_num, offsets);
					if (ret == 0) {
						LOG_INF("SET_SERVO_OFFSETS: Set leg %d offsets", leg_num);
					}
				} else {
					LOG_ERR("Invalid servo_channel/count combination: channel=%d, count=%d", 
					        servo_channel, count);
					return -EINVAL;
				}
				
				if (ret != 0) {
					LOG_ERR("Failed to set servo offsets: %d", ret);
					return ret;
				}
			} else {
				LOG_WRN("SET_SERVO_OFFSETS command received with insufficient data");
				return -EINVAL;
			}
			break;
		}

		case GET_SERVO_OFFSETS: {
			/* Format: [servo_channel (1 byte)] [count (1 byte)] */
			if (msg->length >= 2) {
				uint8_t servo_channel = msg->data[0];
				uint8_t count = msg->data[1];
				
				if (count == 0 || count > 18) {
					LOG_ERR("Invalid offset count: %d (must be 1-18)", count);
					return -EINVAL;
				}
				
				float offsets[18];
				int ret;
				
				if (servo_channel == 0xFF && count == 18) {
					/* Get all 18 servo offsets */
					ret = robot_data_get_all_servo_offsets(offsets);
				} else if (servo_channel < 18 && count == 1) {
					/* Get single servo offset */
					ret = robot_data_get_servo_offset(servo_channel, &offsets[0]);
				} else if (servo_channel < 18 && count == 3 && (servo_channel % 3) == 0) {
					/* Get leg offsets (3 servos starting at servo_channel) */
					uint8_t leg_num = servo_channel / 3;
					ret = robot_data_get_leg_servo_offsets(leg_num, offsets);
				} else {
					LOG_ERR("Invalid servo_channel/count combination: channel=%d, count=%d", 
					        servo_channel, count);
					return -EINVAL;
				}
				
				if (ret != 0) {
					LOG_ERR("Failed to get servo offsets: %d", ret);
					return ret;
				}
				
				/* Send response via zbus */
				struct usb_output_message usb_output_msg;
				uint8_t response_data[74]; /* Max: 2 + 18*4 = 74 bytes */
				if (2 + count * 4 > sizeof(response_data)) {
					LOG_ERR("Response data too large: %d bytes", 2 + count * 4);
					return -EINVAL;
				}
				response_data[0] = servo_channel;
				response_data[1] = count;
				memcpy(&response_data[2], offsets, count * sizeof(float));
				
				command_create_message(&usb_output_msg.cmd_msg, 2 + count * 4, GET_SERVO_OFFSETS, response_data);
				zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);
				
				LOG_INF("GET_SERVO_OFFSETS: Retrieved %d offsets starting at channel %d", count, servo_channel);
			} else {
				LOG_WRN("GET_SERVO_OFFSETS command received with insufficient data");
				return -EINVAL;
			}
			break;
		}

		case GET_SERVO_ANGLES: {
			/* GET_SERVO_ANGLES command: Read all servo angles from robot_data
			 * Format: No input data required
			 * Response: 18 floats (4 bytes each) = 72 bytes total
			 * Order: [angle_0, angle_1, ..., angle_17] in radians
			 */
			float angles[NUM_SERVO_CHANNELS];
			int ret;

			/* Get all servo angles from robot_data */
			ret = robot_data_get_all_servo_angles(angles);
			if (ret != 0) {
				LOG_ERR("Failed to get servo angles: %d", ret);
				return ret;
			}

			/* Send response via zbus */
			struct usb_output_message usb_output_msg;
			uint8_t response_data[NUM_SERVO_CHANNELS * sizeof(float)]; /* 18 * 4 = 72 bytes */
			
			/* Copy angles to response data */
			memcpy(response_data, angles, sizeof(angles));
			
			command_create_message(&usb_output_msg.cmd_msg, sizeof(response_data), GET_SERVO_ANGLES, response_data);
			zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);
			
			LOG_INF("GET_SERVO_ANGLES: Retrieved all %d servo angles", NUM_SERVO_CHANNELS);
			break;
		}

		case SAVE_SERVO_SETTINGS: {
			/* Save servo offsets to flash */
			int ret = device_settings_save();
			if (ret == 0) {
				LOG_INF("SAVE_SERVO_SETTINGS: Servo offsets saved to flash");
			} else {
				LOG_ERR("SAVE_SERVO_SETTINGS: Failed to save offsets: %d", ret);
				return ret;
			}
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

		case SET_ADC_ANGLE_CONVERSION: {
			if (msg->length >= 1) {
				bool enable = msg->data[0] != 0;
				
				struct set_adc_angle_conversion_message angle_conv_msg = {
					.enable = enable
				};
				
				zbus_chan_pub(&set_adc_angle_conversion_chan, &angle_conv_msg, K_NO_WAIT);
			} else {
				LOG_WRN("SET_ADC_ANGLE_CONVERSION command received with insufficient data");
				return -EINVAL;
			}
			break;
		}

		case SET_ADC_CALIBRATION: {
			/* SET_ADC_CALIBRATION: Set calibration for one channel
			 * Format: channel (1 byte) + adc_zero (2 bytes int16_t) + adc_scale (4 bytes float)
			 * Total: 7 bytes
			 */
			if (msg->length >= 7) {
				uint8_t channel = msg->data[0];
				
				/* Extract adc_zero (int16_t, little-endian) */
				int16_t adc_zero = 0;
				adc_zero |= ((int16_t)msg->data[1]) << 0;
				adc_zero |= ((int16_t)msg->data[2]) << 8;
				
				/* Extract adc_scale (float, little-endian) */
				float adc_scale = 0.0f;
				memcpy(&adc_scale, &msg->data[3], sizeof(float));
				
				if (channel >= NUM_SERVO_CHANNELS) {
					LOG_ERR("SET_ADC_CALIBRATION: Invalid channel %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
					return -EINVAL;
				}
				
				int ret = device_settings_set_adc_calibration(channel, adc_zero, adc_scale);
				if (ret == 0) {
					LOG_INF("SET_ADC_CALIBRATION: Channel %d: adc_zero=%d, adc_scale=%.3f", 
					        channel, adc_zero, adc_scale);
				} else {
					LOG_ERR("SET_ADC_CALIBRATION: Failed to set calibration for channel %d: %d", channel, ret);
					return ret;
				}
			} else {
				LOG_WRN("SET_ADC_CALIBRATION command received with insufficient data (need 7 bytes, got %d)", msg->length);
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

		case GET_SERVO_CONFIG: {
			/* GET_SERVO_CONFIG: Returns servo configuration values
			 * Format: Returns 20 bytes: center_pulse (4), range_deg (4), min_pulse (4), max_pulse (4), max_angle (4)
			 * (max_angle included for backward compatibility/display)
			 */
			uint32_t center_pulse, min_pulse, max_pulse;
			float range_deg, max_angle;
			int ret;

			/* Get all servo configuration values from device_settings */
			ret = device_settings_get_servo_center_pulse(&center_pulse);
			if (ret != 0) {
				LOG_ERR("Failed to get servo center pulse: %d", ret);
				return ret;
			}

			ret = device_settings_get_servo_range(&range_deg);
			if (ret != 0) {
				LOG_ERR("Failed to get servo range: %d", ret);
				return ret;
			}

			ret = device_settings_get_servo_min_pulse(&min_pulse);
			if (ret != 0) {
				LOG_ERR("Failed to get servo min pulse: %d", ret);
				return ret;
			}

			ret = device_settings_get_servo_max_pulse(&max_pulse);
			if (ret != 0) {
				LOG_ERR("Failed to get servo max pulse: %d", ret);
				return ret;
			}

			ret = device_settings_get_servo_max_angle(&max_angle);
			if (ret != 0) {
				LOG_ERR("Failed to get servo max angle: %d", ret);
				return ret;
			}

			/* Send response via zbus */
			struct usb_output_message usb_output_msg;
			uint8_t response_data[20];
			
			/* Pack data: center_pulse (4), range_deg (4), min_pulse (4), max_pulse (4), max_angle (4) */
			memcpy(&response_data[0], &center_pulse, sizeof(uint32_t));
			memcpy(&response_data[4], &range_deg, sizeof(float));
			memcpy(&response_data[8], &min_pulse, sizeof(uint32_t));
			memcpy(&response_data[12], &max_pulse, sizeof(uint32_t));
			memcpy(&response_data[16], &max_angle, sizeof(float));
			
			command_create_message(&usb_output_msg.cmd_msg, sizeof(response_data), GET_SERVO_CONFIG, response_data);
			zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);
			
			LOG_INF("GET_SERVO_CONFIG: center=%u, range=%.1f deg, pulses=[%u, %u], max_angle=%.3f",
				center_pulse, range_deg, min_pulse, max_pulse, max_angle);
			break;
		}

		case SET_SERVO_CONFIG: {
			/* SET_SERVO_CONFIG: Set servo configuration values
			 * Format: 8 bytes: center_pulse (4), range_deg (4)
			 * Min/max angles and pulse widths are calculated from the range
			 */
			if (msg->length >= 8) {
				uint32_t center_pulse;
				float range_deg;
				int ret;

				/* Extract data: center_pulse (4), range_deg (4) */
				memcpy(&center_pulse, &msg->data[0], sizeof(uint32_t));
				memcpy(&range_deg, &msg->data[4], sizeof(float));

				/* Validate range */
				if (range_deg <= 0.0f || range_deg > 360.0f) {
					LOG_ERR("Invalid servo range: %.1f (must be 0-360 degrees)", range_deg);
					return -EINVAL;
				}

				/* Set servo configuration values */
				ret = device_settings_set_servo_center_pulse(center_pulse);
				if (ret != 0) {
					LOG_ERR("Failed to set servo center pulse: %d", ret);
					return ret;
				}

				ret = device_settings_set_servo_range(range_deg);
				if (ret != 0) {
					LOG_ERR("Failed to set servo range: %d", ret);
					return ret;
				}

				/* Refresh cached values in servo controller */
				ret = servo_controller_refresh_config();
				if (ret != 0) {
					LOG_WRN("Failed to refresh servo config cache: %d", ret);
					/* Continue anyway - values are set in device_settings */
				}

				LOG_INF("SET_SERVO_CONFIG: center=%u, range=%.1f deg",
					center_pulse, range_deg);
			} else {
				LOG_WRN("SET_SERVO_CONFIG command received with insufficient data (need 8 bytes, got %d)", msg->length);
				return -EINVAL;
			}
			break;
		}

		case ENABLE_DATA_LOG: {
			/* ENABLE_DATA_LOG command: Enable/disable DMA data logging
			 * Format: data[0] = enable flag (0 = disable, non-zero = enable)
			 */
			if (msg->length >= 1) {
				uint8_t enable_flag = msg->data[0];
				
				if (enable_flag != 0) {
					int ret = dma_logger_enable();
					if (ret != 0) {
						LOG_ERR("Failed to enable DMA logging: %d", ret);
						return ret;
					}
					LOG_INF("ENABLE_DATA_LOG: DMA logging enabled");
				} else {
					int ret = dma_logger_disable();
					if (ret != 0) {
						LOG_ERR("Failed to disable DMA logging: %d", ret);
						return ret;
					}
					LOG_INF("ENABLE_DATA_LOG: DMA logging disabled");
				}
			} else {
				/* No data provided - toggle current state */
				if (dma_logger_is_enabled()) {
					dma_logger_disable();
					LOG_INF("ENABLE_DATA_LOG: DMA logging disabled (toggle)");
				} else {
					dma_logger_enable();
					LOG_INF("ENABLE_DATA_LOG: DMA logging enabled (toggle)");
				}
			}
			break;
		}

		case READ_DATA_LOG: {
			/* READ_DATA_LOG command: Read a log entry from DMA buffer
			 * Format: data[0-3] = index (uint32_t, little-endian)
			 * Response: data[0-3] = index, data[4-115] = complete robot_log_data_t (112 bytes)
			 * If index is out of range, return index = 0xFFFFFFFF
			 */
			if (msg->length >= 4) {
				uint32_t index;
				struct robot_log_data_t log_data;
				int ret;

				/* Extract index from data (little-endian uint32_t) */
				index = 0;
				index |= ((uint32_t)msg->data[0]) << 0;
				index |= ((uint32_t)msg->data[1]) << 8;
				index |= ((uint32_t)msg->data[2]) << 16;
				index |= ((uint32_t)msg->data[3]) << 24;

				/* Get log entry from DMA buffer */
				ret = dma_logger_get_entry(index, &log_data);
				if (ret != 0) {
					/* Index out of range - return error response */
					struct usb_output_message usb_output_msg;
					uint8_t response_data[4];
					uint32_t error_index = 0xFFFFFFFF;

					memcpy(&response_data[0], &error_index, sizeof(uint32_t));
					command_create_message(&usb_output_msg.cmd_msg, 4, READ_DATA_LOG, response_data);
					zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);

					LOG_WRN("READ_DATA_LOG: Index %u out of range", index);
					return ret;
				}

				/* Prepare response data: index (4 bytes) + complete robot_log_data_t (148 bytes) = 152 bytes */
				/* robot_log_data_t: timestamp (4) + adc_values[18] (72 bytes, float) + servo_angles[18] (72 bytes, float) = 148 bytes */
				struct usb_output_message usb_output_msg;
				uint8_t response_data[152];

				/* Pack index */
				memcpy(&response_data[0], &index, sizeof(uint32_t));

				/* Pack robot_log_data_t structure */
				memcpy(&response_data[4], &log_data.timestamp_ms, sizeof(uint32_t));
				/* ADC values are now floats (radians) - 18 * 4 = 72 bytes */
				memcpy(&response_data[8], log_data.adc_values, sizeof(log_data.adc_values));
				/* Servo angles are floats (radians) - 18 * 4 = 72 bytes */
				memcpy(&response_data[80], log_data.servo_angles, sizeof(log_data.servo_angles));

				/* Create and send response message */
				command_create_message(&usb_output_msg.cmd_msg, sizeof(response_data), READ_DATA_LOG, response_data);
				zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);

				LOG_DBG("READ_DATA_LOG: Read entry at index %u", index);
			} else {
				LOG_WRN("READ_DATA_LOG command received with insufficient data (need 4 bytes, got %d)", msg->length);
				return -EINVAL;
			}
			break;
		}

		case ENABLE_IMU_ACCEL: {
			/* ENABLE_IMU_ACCEL command: Enable/disable accelerometer
			 * Format: data[0] = enable flag (0 = disable, non-zero = enable)
			 */
			if (msg->length >= 1) {
				uint8_t enable_flag = msg->data[0];
				
				if (enable_flag != 0) {
					int ret = imu_thread_enable_accel();
					if (ret != 0) {
						LOG_ERR("Failed to enable accelerometer: %d", ret);
						return ret;
					}
					LOG_INF("ENABLE_IMU_ACCEL: Accelerometer enabled");
				} else {
					int ret = imu_thread_disable_accel();
					if (ret != 0) {
						LOG_ERR("Failed to disable accelerometer: %d", ret);
						return ret;
					}
					LOG_INF("ENABLE_IMU_ACCEL: Accelerometer disabled");
				}
			} else {
				/* No data provided - toggle current state */
				if (imu_thread_is_accel_enabled()) {
					imu_thread_disable_accel();
					LOG_INF("ENABLE_IMU_ACCEL: Accelerometer disabled (toggle)");
				} else {
					imu_thread_enable_accel();
					LOG_INF("ENABLE_IMU_ACCEL: Accelerometer enabled (toggle)");
				}
			}
			break;
		}

		case ENABLE_IMU_GYRO: {
			/* ENABLE_IMU_GYRO command: Enable/disable gyroscope
			 * Format: data[0] = enable flag (0 = disable, non-zero = enable)
			 */
			if (msg->length >= 1) {
				uint8_t enable_flag = msg->data[0];
				
				if (enable_flag != 0) {
					int ret = imu_thread_enable_gyro();
					if (ret != 0) {
						LOG_ERR("Failed to enable gyroscope: %d", ret);
						return ret;
					}
					LOG_INF("ENABLE_IMU_GYRO: Gyroscope enabled");
				} else {
					int ret = imu_thread_disable_gyro();
					if (ret != 0) {
						LOG_ERR("Failed to disable gyroscope: %d", ret);
						return ret;
					}
					LOG_INF("ENABLE_IMU_GYRO: Gyroscope disabled");
				}
			} else {
				/* No data provided - toggle current state */
				if (imu_thread_is_gyro_enabled()) {
					imu_thread_disable_gyro();
					LOG_INF("ENABLE_IMU_GYRO: Gyroscope disabled (toggle)");
				} else {
					imu_thread_enable_gyro();
					LOG_INF("ENABLE_IMU_GYRO: Gyroscope enabled (toggle)");
				}
			}
			break;
		}

		case GET_IMU_DATA: {
			/* GET_IMU_DATA command: Read and publish IMU data over USB
			 * Response: timestamp (4 bytes) + accel[3] (6 bytes, int16_t) + gyro[3] (6 bytes, int16_t) = 16 bytes
			 */
			struct imu_data_t imu_data;
			int ret;

			ret = robot_data_get_imu_data(&imu_data);
			if (ret != 0) {
				LOG_ERR("Failed to get IMU data: %d", ret);
				return ret;
			}

			/* Prepare response data: timestamp (4) + accel[3] (6) + gyro[3] (6) = 16 bytes */
			struct usb_output_message usb_output_msg;
			uint8_t response_data[16];

			/* Pack timestamp (4 bytes, little-endian) */
			memcpy(&response_data[0], &imu_data.timestamp_ms, sizeof(uint32_t));

			/* Pack accelerometer data (6 bytes, 3 x int16_t, little-endian) */
			memcpy(&response_data[4], imu_data.accel, sizeof(imu_data.accel));

			/* Pack gyroscope data (6 bytes, 3 x int16_t, little-endian) */
			memcpy(&response_data[10], imu_data.gyro, sizeof(imu_data.gyro));

			/* Create and send response message */
			command_create_message(&usb_output_msg.cmd_msg, sizeof(response_data), GET_IMU_DATA, response_data);
			zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);

			LOG_DBG("GET_IMU_DATA: Published IMU data (timestamp=%u)", imu_data.timestamp_ms);
			break;
		}

		case SET_IMU_USB_LOG: {
			/* SET_IMU_USB_LOG command: Enable/disable automatic IMU data publishing to USB
			 * Format: data[0] = enable flag (0 = disable, non-zero = enable)
			 */
			if (msg->length >= 1) {
				bool enable = msg->data[0] != 0;
				
				int ret = imu_thread_set_usb_log(enable);
				if (ret != 0) {
					LOG_ERR("Failed to set IMU USB log state: %d", ret);
					return ret;
				}
				LOG_INF("SET_IMU_USB_LOG: IMU USB logging %s", enable ? "enabled" : "disabled");
			} else {
				/* No data provided - toggle current state */
				if (imu_thread_get_usb_log()) {
					imu_thread_set_usb_log(false);
					LOG_INF("SET_IMU_USB_LOG: IMU USB logging disabled (toggle)");
				} else {
					imu_thread_set_usb_log(true);
					LOG_INF("SET_IMU_USB_LOG: IMU USB logging enabled (toggle)");
				}
			}
			break;
		}

		case GET_IMU_CONFIG: {
			/* GET_IMU_CONFIG command: Get IMU configuration settings
			 * Response: 8 bytes: accel_pwr_mode (1), accel_odr (1), accel_fs (1), accel_lpf (1),
			 *                      gyro_pwr_mode (1), gyro_odr (1), gyro_fs (1), gyro_lpf (1)
			 */
			uint8_t accel_pwr_mode, accel_odr, accel_fs, accel_lpf;
			uint8_t gyro_pwr_mode, gyro_odr, gyro_fs, gyro_lpf;
			int ret;

			ret = device_settings_get_imu_accel_pwr_mode(&accel_pwr_mode);
			if (ret != 0) {
				LOG_ERR("Failed to get accel power mode: %d", ret);
				return ret;
			}
			ret = device_settings_get_imu_accel_odr(&accel_odr);
			if (ret != 0) {
				LOG_ERR("Failed to get accel ODR: %d", ret);
				return ret;
			}
			ret = device_settings_get_imu_accel_fs(&accel_fs);
			if (ret != 0) {
				LOG_ERR("Failed to get accel FS: %d", ret);
				return ret;
			}
			ret = device_settings_get_imu_accel_lpf(&accel_lpf);
			if (ret != 0) {
				LOG_ERR("Failed to get accel LPF: %d", ret);
				return ret;
			}
			ret = device_settings_get_imu_gyro_pwr_mode(&gyro_pwr_mode);
			if (ret != 0) {
				LOG_ERR("Failed to get gyro power mode: %d", ret);
				return ret;
			}
			ret = device_settings_get_imu_gyro_odr(&gyro_odr);
			if (ret != 0) {
				LOG_ERR("Failed to get gyro ODR: %d", ret);
				return ret;
			}
			ret = device_settings_get_imu_gyro_fs(&gyro_fs);
			if (ret != 0) {
				LOG_ERR("Failed to get gyro FS: %d", ret);
				return ret;
			}
			ret = device_settings_get_imu_gyro_lpf(&gyro_lpf);
			if (ret != 0) {
				LOG_ERR("Failed to get gyro LPF: %d", ret);
				return ret;
			}

			/* Prepare response data: 8 bytes */
			struct usb_output_message usb_output_msg;
			uint8_t response_data[8];
			response_data[0] = accel_pwr_mode;
			response_data[1] = accel_odr;
			response_data[2] = accel_fs;
			response_data[3] = accel_lpf;
			response_data[4] = gyro_pwr_mode;
			response_data[5] = gyro_odr;
			response_data[6] = gyro_fs;
			response_data[7] = gyro_lpf;

			command_create_message(&usb_output_msg.cmd_msg, sizeof(response_data), GET_IMU_CONFIG, response_data);
			zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);

			LOG_INF("GET_IMU_CONFIG: accel_pwr=%d, accel_odr=0x%02X, accel_fs=0x%02X, accel_lpf=%d, gyro_pwr=%d, gyro_odr=0x%02X, gyro_fs=%d, gyro_lpf=%d",
				accel_pwr_mode, accel_odr, accel_fs, accel_lpf, gyro_pwr_mode, gyro_odr, gyro_fs, gyro_lpf);
			break;
		}

		case SET_IMU_CONFIG: {
			/* SET_IMU_CONFIG command: Set IMU configuration settings
			 * Format: 8 bytes: accel_pwr_mode (1), accel_odr (1), accel_fs (1), accel_lpf (1),
			 *                    gyro_pwr_mode (1), gyro_odr (1), gyro_fs (1), gyro_lpf (1)
			 */
			if (msg->length >= 8) {
				uint8_t accel_pwr_mode = msg->data[0];
				uint8_t accel_odr = msg->data[1];
				uint8_t accel_fs = msg->data[2];
				uint8_t accel_lpf = msg->data[3];
				uint8_t gyro_pwr_mode = msg->data[4];
				uint8_t gyro_odr = msg->data[5];
				uint8_t gyro_fs = msg->data[6];
				uint8_t gyro_lpf = msg->data[7];
				int ret;

				/* Set all IMU settings */
				ret = device_settings_set_imu_accel_pwr_mode(accel_pwr_mode);
				if (ret != 0) {
					LOG_ERR("Failed to set accel power mode: %d", ret);
					return ret;
				}
				ret = device_settings_set_imu_accel_odr(accel_odr);
				if (ret != 0) {
					LOG_ERR("Failed to set accel ODR: %d", ret);
					return ret;
				}
				ret = device_settings_set_imu_accel_fs(accel_fs);
				if (ret != 0) {
					LOG_ERR("Failed to set accel FS: %d", ret);
					return ret;
				}
				ret = device_settings_set_imu_accel_lpf(accel_lpf);
				if (ret != 0) {
					LOG_ERR("Failed to set accel LPF: %d", ret);
					return ret;
				}
				ret = device_settings_set_imu_gyro_pwr_mode(gyro_pwr_mode);
				if (ret != 0) {
					LOG_ERR("Failed to set gyro power mode: %d", ret);
					return ret;
				}
				ret = device_settings_set_imu_gyro_odr(gyro_odr);
				if (ret != 0) {
					LOG_ERR("Failed to set gyro ODR: %d", ret);
					return ret;
				}
				ret = device_settings_set_imu_gyro_fs(gyro_fs);
				if (ret != 0) {
					LOG_ERR("Failed to set gyro FS: %d", ret);
					return ret;
				}
				ret = device_settings_set_imu_gyro_lpf(gyro_lpf);
				if (ret != 0) {
					LOG_ERR("Failed to set gyro LPF: %d", ret);
					return ret;
				}

				/* Reconfigure IMU with new settings */
				ret = imu_thread_reconfigure();
				if (ret != 0) {
					LOG_ERR("Failed to reconfigure IMU: %d", ret);
					return ret;
				}

				LOG_INF("SET_IMU_CONFIG: accel_pwr=%d, accel_odr=0x%02X, accel_fs=0x%02X, accel_lpf=%d, gyro_pwr=%d, gyro_odr=0x%02X, gyro_fs=%d, gyro_lpf=%d",
					accel_pwr_mode, accel_odr, accel_fs, accel_lpf, gyro_pwr_mode, gyro_odr, gyro_fs, gyro_lpf);
			} else {
				LOG_WRN("SET_IMU_CONFIG command received with insufficient data (need 8 bytes, got %d)", msg->length);
				return -EINVAL;
			}
			break;
		}

		case GET_ADC_VALUES: {
			/* GET_ADC_VALUES command: Read ADC values from robot_data
			 * Format: No input data required
			 * Response: 18 floats (4 bytes each) = 72 bytes total
			 * Order: [adc_0, adc_1, ..., adc_17] in radians
			 */
			struct robot_log_data_t log_data;
			int ret;

			/* Get ADC log data from robot_data */
			ret = robot_data_get_adc_log_data(&log_data);
			if (ret != 0) {
				LOG_ERR("Failed to get ADC log data: %d", ret);
				return ret;
			}

			/* Send response via zbus */
			struct usb_output_message usb_output_msg;
			uint8_t response_data[NUM_ADC_CHANNELS * sizeof(float)]; /* 18 * 4 = 72 bytes */
			
			/* Copy ADC values to response data */
			memcpy(response_data, log_data.adc_values, sizeof(log_data.adc_values));
			
			command_create_message(&usb_output_msg.cmd_msg, sizeof(response_data), GET_ADC_VALUES, response_data);
			zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);
			
			LOG_INF("GET_ADC_VALUES: Retrieved all %d ADC values", NUM_ADC_CHANNELS);
			break;
		}

		case REBOOT_DEVICE: {
			/* REBOOT_DEVICE command: Reboot the device
			 * No data required
			 */
			LOG_INF("REBOOT_DEVICE: Rebooting device...");
			/* Give time for log message to be sent */
			k_msleep(100);
			/* Reboot using sys_reboot */
			sys_reboot(SYS_REBOOT_COLD);
			break;
		}

		case ENABLE_GAIT: {
			/* ENABLE_GAIT command: Enable/disable gait thread
			 * Format: data[0] = enable flag (0 = disable, non-zero = enable)
			 */
			if (msg->length >= 1) {
				uint8_t enable_flag = msg->data[0];
				
				if (enable_flag != 0) {
					int ret = gait_thread_enable();
					if (ret != 0) {
						LOG_ERR("Failed to enable gait thread: %d", ret);
						return ret;
					}
					LOG_INF("ENABLE_GAIT: Gait thread enabled");
				} else {
					int ret = gait_thread_disable();
					if (ret != 0) {
						LOG_ERR("Failed to disable gait thread: %d", ret);
						return ret;
					}
					LOG_INF("ENABLE_GAIT: Gait thread disabled");
				}
			} else {
				/* No data provided - toggle current state */
				if (gait_thread_is_enabled()) {
					gait_thread_disable();
					LOG_INF("ENABLE_GAIT: Gait thread disabled (toggle)");
				} else {
					gait_thread_enable();
					LOG_INF("ENABLE_GAIT: Gait thread enabled (toggle)");
				}
			}
			break;
		}

		case SET_GAIT: {
			/* SET_GAIT command: Set gait selection
			 * Format: data[0] = gait type (0=TRIPOD, 1=WAVE, 2=RIPPLE)
			 */
			if (msg->length >= 1) {
				uint8_t gait_type = msg->data[0];
				
				if (gait_type >= NUM_GAITS) {
					LOG_ERR("Invalid gait type: %d (max: %d)", gait_type, NUM_GAITS - 1);
					return -EINVAL;
				}
				
				int ret = gait_change((enum gait_type_e)gait_type);
				if (ret != 0) {
					LOG_ERR("Failed to change gait: %d", ret);
					return ret;
				}
				
				LOG_INF("SET_GAIT: Gait set to %d", gait_type);
			} else {
				LOG_WRN("SET_GAIT command received with insufficient data (need 1 byte, got %d)", msg->length);
				return -EINVAL;
			}
			break;
		}

		case SET_GAIT_TIMESTEP: {
			/* SET_GAIT_TIMESTEP command: Set gait update period
			 * Format: data contains 1 uint32_t (4 bytes, little-endian)
			 */
			if (msg->length >= 4) {
				uint32_t timestep_ms = 0;
				timestep_ms |= ((uint32_t)msg->data[0]) << 0;
				timestep_ms |= ((uint32_t)msg->data[1]) << 8;
				timestep_ms |= ((uint32_t)msg->data[2]) << 16;
				timestep_ms |= ((uint32_t)msg->data[3]) << 24;
				
				int ret = robot_data_set_gait_timestep(timestep_ms);
				if (ret != 0) {
					LOG_ERR("Failed to set gait timestep: %d", ret);
					return ret;
				}
				
				LOG_INF("SET_GAIT_TIMESTEP: Timestep set to %u ms", timestep_ms);
			} else {
				LOG_WRN("SET_GAIT_TIMESTEP command received with insufficient data (need 4 bytes, got %d)", msg->length);
				return -EINVAL;
			}
			break;
		}

		case SET_VELOCITY: {
			/* SET_VELOCITY command: Set velocity (X, Y)
			 * Format: data contains 2 floats (4 bytes each) = 8 bytes total
			 * Order: [vel_x, vel_y]
			 */
			if (msg->length >= (2 * sizeof(float))) {
				struct velocity_t vel;
				
				/* Copy float data from command message */
				memcpy(&vel.X, &msg->data[0], sizeof(float));
				memcpy(&vel.Y, &msg->data[4], sizeof(float));
				
				int ret = robot_data_set_velocity(&vel);
				if (ret != 0) {
					LOG_ERR("Failed to set velocity: %d", ret);
					return ret;
				}
				
				LOG_DBG("SET_VELOCITY command received: vel=[%.3f, %.3f]", vel.X, vel.Y);
			} else {
				LOG_WRN("SET_VELOCITY command received with insufficient data (need %d bytes, got %d)",
					2 * sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case SET_ACCELERATION: {
			/* SET_ACCELERATION command: Set acceleration (X, Y)
			 * Format: data contains 2 floats (4 bytes each) = 8 bytes total
			 * Order: [accel_x, accel_y]
			 */
			if (msg->length >= (2 * sizeof(float))) {
				float acceleration[2];
				
				/* Copy float data from command message */
				memcpy(&acceleration[0], &msg->data[0], sizeof(float));
				memcpy(&acceleration[1], &msg->data[4], sizeof(float));
				
				int ret = robot_data_set_acceleration(acceleration);
				if (ret != 0) {
					LOG_ERR("Failed to set acceleration: %d", ret);
					return ret;
				}
				
				LOG_DBG("SET_ACCELERATION command received: accel=[%.3f, %.3f]", 
					acceleration[0], acceleration[1]);
			} else {
				LOG_WRN("SET_ACCELERATION command received with insufficient data (need %d bytes, got %d)",
					2 * sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case SET_MAX_VELOCITY: {
			/* SET_MAX_VELOCITY command: Set maximum velocity magnitude
			 * Format: data contains 1 float (4 bytes)
			 */
			if (msg->length >= sizeof(float)) {
				float max_velocity;
				
				/* Copy float data from command message */
				memcpy(&max_velocity, &msg->data[0], sizeof(float));
				
				int ret = robot_data_set_max_velocity(max_velocity);
				if (ret != 0) {
					LOG_ERR("Failed to set max velocity: %d", ret);
					return ret;
				}
				
				LOG_INF("SET_MAX_VELOCITY command received: max_velocity=%.3f", max_velocity);
			} else {
				LOG_WRN("SET_MAX_VELOCITY command received with insufficient data (need %d bytes, got %d)",
					sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case SET_FRICTION: {
			/* SET_FRICTION command: Set friction coefficient
			 * Format: data contains 1 float (4 bytes)
			 */
			if (msg->length >= sizeof(float)) {
				float friction;
				
				/* Copy float data from command message */
				memcpy(&friction, &msg->data[0], sizeof(float));
				
				int ret = robot_data_set_friction(friction);
				if (ret != 0) {
					LOG_ERR("Failed to set friction: %d", ret);
					return ret;
				}
				
				LOG_INF("SET_FRICTION command received: friction=%.3f", friction);
			} else {
				LOG_WRN("SET_FRICTION command received with insufficient data (need %d bytes, got %d)",
					sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case SET_WALK_HEIGHT: {
			/* SET_WALK_HEIGHT command: Set walk height (how low the Bezier curve base is)
			 * Format: data contains 1 float (4 bytes) - walk height in mm (base Z offset)
			 */
			if (msg->length >= sizeof(float)) {
				float walk_height;
				
				/* Copy float data from command message */
				memcpy(&walk_height, &msg->data[0], sizeof(float));
				
				int ret = robot_data_set_walk_height(walk_height);
				if (ret != 0) {
					LOG_ERR("Failed to set walk height: %d", ret);
					return ret;
				}
				
				LOG_INF("SET_WALK_HEIGHT command received: walk_height=%.3f mm", walk_height);
			} else {
				LOG_WRN("SET_WALK_HEIGHT command received with insufficient data (need %d bytes, got %d)",
					sizeof(float), msg->length);
				return -EINVAL;
			}
			break;
		}

		case SET_STEP_HEIGHT: {
			/* SET_STEP_HEIGHT command: Set step height (how high legs lift during swing)
			 * Format: data contains 1 float (4 bytes) - step height in mm (Bezier arc height)
			 */
			if (msg->length >= sizeof(float)) {
				float step_height;
				
				/* Copy float data from command message */
				memcpy(&step_height, &msg->data[0], sizeof(float));
				
				int ret = robot_data_set_step_height(step_height);
				if (ret != 0) {
					LOG_ERR("Failed to set step height: %d", ret);
					return ret;
				}
				
				LOG_INF("SET_STEP_HEIGHT command received: step_height=%.3f mm", step_height);
			} else {
				LOG_WRN("SET_STEP_HEIGHT command received with insufficient data (need %d bytes, got %d)",
					sizeof(float), msg->length);
				return -EINVAL;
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

