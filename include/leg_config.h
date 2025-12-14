#ifndef LEG_CONFIG_H
#define LEG_CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "device_settings.h"

struct leg_config_t {
	float x;
	float y;
	float z;
	float rotation;
	uint16_t coxa_length;
	uint16_t femur_length;
	uint16_t tibia_length;
	uint8_t servo_coxa;
	uint8_t servo_femur;
	uint8_t servo_tibia;
	bool servo_coxa_inverted;
	bool servo_femur_inverted;
	bool servo_tibia_inverted;
};

const struct leg_config_t* leg_config_get(uint8_t leg_num);
bool leg_config_is_servo_inverted(uint8_t servo_channel);

#endif /* LEG_CONFIG_H */

