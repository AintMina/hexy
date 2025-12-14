#ifndef COMMAND_MESSAGE_H
#define COMMAND_MESSAGE_H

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

#include <stdint.h>


#define PREFIX 0x69
#define ID 0x00

enum commands_e {
    COMMAND_ERROR,
    LEGS_XYZ,
    LEG_1_XYZ,
    LEG_2_XYZ,
    LEG_3_XYZ,
    LEG_4_XYZ,
    LEG_5_XYZ,
    LEG_6_XYZ,
    MOVE,
    MOVE_X,
    MOVE_Y,
    MOVE_Z,
    MOVE_ROTATION,
    JOINTS,
    JOINTS_LEG_1,
    JOINTS_LEG_2,
    JOINTS_LEG_3,
    JOINTS_LEG_4,
    JOINTS_LEG_5,
    JOINTS_LEG_6,
    LEGS_ADC,
    LEDS,
    VOLTAGE,
    CURRENT,
    ENABLE_LEG,
    SET_SERVO_OFFSETS,
    GET_SERVO_OFFSETS,
    GET_SERVO_ANGLES,
    SAVE_SERVO_SETTINGS,
    SET_ADC_INTERVAL,
    SET_ADC_AVERAGE_COUNT,
    SET_ADC_USB_LOG,
    SET_ADC_ANGLE_CONVERSION,
    SET_ADC_CALIBRATION,
    ENABLE_SERVO_CONTROLLER,
    GET_SERVO_CONFIG,
    SET_SERVO_CONFIG,
    ENABLE_DATA_LOG,
    READ_DATA_LOG,
    ENABLE_IMU_ACCEL,
    ENABLE_IMU_GYRO,
    GET_IMU_DATA,
    SET_IMU_USB_LOG,
    GET_IMU_CONFIG,
    SET_IMU_CONFIG,
    GET_ADC_VALUES,
    REBOOT_DEVICE,
    ENABLE_GAIT,
    SET_GAIT,
    SET_GAIT_TIMESTEP,
    SET_VELOCITY,
    SET_ACCELERATION,
    SET_MAX_VELOCITY,
    SET_FRICTION,
    SET_WALK_HEIGHT,
    SET_STEP_HEIGHT,
    COMMAND_ENUM_SIZE,
};

struct command_message_t {
    uint8_t prefix;
    uint8_t length;
    uint8_t id;
    uint8_t command;
    uint8_t data[160];  /* Increased to 160 to fit one complete robot_log_data_t (148 bytes) + index (4 bytes) = 152 bytes + headroom */
    uint8_t crc;
}__attribute__((packed));

void command_message_init(struct command_message_t *msg);
void command_create_message(struct command_message_t *msg, uint8_t length, enum commands_e command, uint8_t data[160]);
uint8_t command_calculate_crc(struct command_message_t *msg);

#endif