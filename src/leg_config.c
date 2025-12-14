#include "leg_config.h"
#include <zephyr/logging/log.h>
#include <errno.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

LOG_MODULE_REGISTER(leg_config, LOG_LEVEL_INF);

static const float X_1 = 74.0f;
/* Y_1 = round((abs(X_1 / tan(π/6))) * 100) / 100 = 128.17 */
static const float Y_1 = 128.17f;
static const float X_2 = 115.0f;

static const uint16_t COXA_LENGTH = 65;
static const uint16_t FEMUR_LENGTH = 120;
static const uint16_t TIBIA_LENGTH = 200;

/* x, y, z (mm), rotation (rad), coxa_length, femur_length, tibia_length (mm), servo_coxa, servo_femur, servo_tibia */
static const struct leg_config_t leg_configs[NUM_LEGS] = {
	{ -X_1, Y_1, 0.0f, 2.0f * M_PI / 3.0f, COXA_LENGTH, FEMUR_LENGTH, TIBIA_LENGTH, 0, 1, 2 },
	{ -X_2, 0.0f, 0.0f, M_PI, COXA_LENGTH, FEMUR_LENGTH, TIBIA_LENGTH, 3, 4, 5 },
	{ -X_1, -Y_1, 0.0f, 4.0f * M_PI / 3.0f, COXA_LENGTH, FEMUR_LENGTH, TIBIA_LENGTH, 6, 7, 8 },
	{ X_1, -Y_1, 0.0f, 5.0f * M_PI / 3.0f, COXA_LENGTH, FEMUR_LENGTH, TIBIA_LENGTH, 9, 10, 11 },
	{ X_2, 0.0f, 0.0f, 0.0f, COXA_LENGTH, FEMUR_LENGTH, TIBIA_LENGTH, 12, 13, 14 },
	{ X_1, Y_1, 0.0f, M_PI / 3.0f, COXA_LENGTH, FEMUR_LENGTH, TIBIA_LENGTH, 15, 16, 17 },
};

const struct leg_config_t* leg_config_get(uint8_t leg_num) {
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return NULL;
	}
	return &leg_configs[leg_num];
}

