#include "message_parser.h"
#include "command_message.h"
#include <string.h>

#define RX_BUF_SIZE 256

bool message_parse_byte(uint8_t byte, struct command_message_t *msg, size_t *rx_index) {
    static uint8_t rx_buffer[RX_BUF_SIZE];
    
    /* Look for PREFIX byte to start a new message */
    if (*rx_index == 0) {
        if (byte == PREFIX) {
            rx_buffer[*rx_index] = byte;
            (*rx_index)++;
        }
        return false;
    }

    /* Store byte in buffer */
    if (*rx_index < RX_BUF_SIZE) {
        rx_buffer[*rx_index] = byte;
        (*rx_index)++;
    } else {
        /* Buffer overflow */
        *rx_index = 0;
        return false;
    }

    /* Check if we have at least prefix + length + id + command */
    if (*rx_index >= 4) {
        uint8_t expected_length = rx_buffer[1];
        /* Total message size = prefix(1) + length(1) + id(1) + command(1) + data(length) + crc(1) */
        size_t total_size = 4 + expected_length + 1;

        if (*rx_index >= total_size) {
            /* We have a complete message */
            memcpy(msg, rx_buffer, total_size);
            
            /* Extract CRC from data[length] position */
            uint8_t received_crc = msg->data[msg->length];
            
            /* Calculate expected CRC */
            uint8_t calculated_crc = command_calculate_crc(msg);
            
            /* Reset for next message */
            *rx_index = 0;
            
            if (received_crc == calculated_crc && msg->id == ID) {
                return true;
            }
        }
    }
    
    return false;
}

bool message_validate(const struct command_message_t *msg) {
    if (msg->prefix != PREFIX) {
        return false;
    }
    if (msg->id != ID) {
        return false;
    }
    
    uint8_t calculated_crc = command_calculate_crc(msg);
    uint8_t received_crc = msg->data[msg->length];
    
    return calculated_crc == received_crc;
}

const char* command_to_topic(enum commands_e command) {
    switch (command) {
        case LEGS_XYZ:
        case LEG_1_XYZ:
        case LEG_2_XYZ:
        case LEG_3_XYZ:
        case LEG_4_XYZ:
        case LEG_5_XYZ:
        case LEG_6_XYZ:
            return "servo2350/command/legs";
            
        case MOVE:
        case MOVE_X:
        case MOVE_Y:
        case MOVE_Z:
        case MOVE_ROTATION:
            return "servo2350/command/move";
            
        case JOINTS:
        case JOINTS_LEG_1:
        case JOINTS_LEG_2:
        case JOINTS_LEG_3:
        case JOINTS_LEG_4:
        case JOINTS_LEG_5:
        case JOINTS_LEG_6:
            return "servo2350/command/joints";
            
        case ENABLE_GAIT:
        case SET_GAIT:
        case SET_GAIT_TIMESTEP:
        case SET_VELOCITY:
        case SET_ACCELERATION:
        case SET_MAX_VELOCITY:
        case SET_FRICTION:
        case SET_WALK_HEIGHT:
        case SET_STEP_HEIGHT:
            return "servo2350/command/control";
            
        case SET_SERVO_OFFSETS:
        case GET_SERVO_OFFSETS:
        case GET_SERVO_ANGLES:
        case SAVE_SERVO_SETTINGS:
        case GET_SERVO_CONFIG:
        case SET_SERVO_CONFIG:
            return "servo2350/command/servo";
            
        case LEGS_ADC:
        case SET_ADC_INTERVAL:
        case SET_ADC_AVERAGE_COUNT:
        case SET_ADC_USB_LOG:
        case SET_ADC_ANGLE_CONVERSION:
        case SET_ADC_CALIBRATION:
        case GET_ADC_VALUES:
            return "servo2350/command/adc";
            
        case ENABLE_IMU_ACCEL:
        case ENABLE_IMU_GYRO:
        case GET_IMU_DATA:
        case SET_IMU_USB_LOG:
        case GET_IMU_CONFIG:
        case SET_IMU_CONFIG:
            return "servo2350/command/imu";
            
        case LEDS:
        case REBOOT_DEVICE:
        case ENABLE_DATA_LOG:
        case READ_DATA_LOG:
        case ENABLE_SERVO_CONTROLLER:
        case VOLTAGE:
        case CURRENT:
        case ENABLE_LEG:
            return "servo2350/command/system";
            
        default:
            return "servo2350/command/system";
    }
}

enum commands_e topic_to_command(const char *topic) {
    /* This function is not used in the current implementation since
     * we receive commands via MQTT with the command already in the message.
     * But we keep it for potential future use.
     */
    (void)topic;
    return COMMAND_ERROR;
}

