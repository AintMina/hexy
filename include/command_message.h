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
    LEGS_ADC,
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
    SET_SERVO_OFFSETS,
    GET_SERVO_OFFSETS,
    SAVE_SERVO_SETTINGS,
    SET_ADC_INTERVAL,
    SET_ADC_AVERAGE_COUNT,
    SET_ADC_USB_LOG,
    SET_ADC_ANGLE_CONVERSION,
    SET_ADC_CALIBRATION,
    ENABLE_SERVO_CONTROLLER,
    GET_SERVO_CONFIG,
    SET_SERVO_CONFIG,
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
    uint8_t data[80];  /* Increased to 80 to fit ADC angles (4 timestamp + 18*4 angles = 76 bytes) + CRC at data[76] */
    uint8_t crc;
}__attribute__((packed));

void command_message_init(struct command_message_t *msg);
void command_create_message(struct command_message_t *msg, uint8_t length, enum commands_e command, uint8_t data[80]);
uint8_t command_calculate_crc(struct command_message_t *msg);

#endif