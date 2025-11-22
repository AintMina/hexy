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
    LEDS,
    VOLTAGE,
    CURRENT,
    SET_MODE,
        /* SLEEP */
        /* IDLE */
        /* DELTA_POSITION */
        /* LEG_POSITION */
        /* JOINT_POSITION */
        /* CALIBRATION */
    ENABLE_LEG,
    SET_LEG_SERVO_OFFSETS,
    GET_LEG_SERVO_SETTINGS,
    SAVE_SERVO_SETTINGS,
    COMMAND_ENUM_SIZE,
};

enum mode_e {
    MODE_SLEEP,
    MODE_IDLE,
    MODE_DELTA_POSITION,
    MODE_LEG_POSITION,
    MODE_JOINT_POSITION,
    MODE_CALIBRATION,
    MODE_NR_MODES,
};

struct command_message_t {
    uint8_t prefix;
    uint8_t length;
    uint8_t id;
    uint8_t command;
    uint8_t data[32];
    uint8_t crc;
}__attribute__((packed));

struct joystick_message_t {
    uint8_t id;
    uint8_t prefix;
    uint8_t x_left;
    uint8_t y_left;
    uint8_t x_right;
    uint8_t y_right;
    uint8_t buttons;
    uint8_t shoulder_left;
    uint8_t shoulder_right;
    uint8_t gyro_x;
    uint8_t gyro_y;
    uint8_t gyro_z;
    uint8_t acc_x;
    uint8_t acc_y;
    uint8_t acc_z;
} __attribute__((packed));

void command_message_init(struct command_message_t *msg);
void command_create_message(struct command_message_t *msg, uint8_t length, enum commands_e command, uint8_t data[32]);
uint8_t command_calculate_crc(struct command_message_t *msg);

#endif