#include "kinematics.h"
#include "leg_config.h"
#include "robot_data.h"
#include <zephyr/logging/log.h>
#include <math.h>
#include <errno.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

LOG_MODULE_REGISTER(kinematics, LOG_LEVEL_INF);

/* Inverse Kinematics Functions */

int kinematics_calculate_tibia_angle(uint8_t leg_num, float *angle) {
	if (angle == NULL) {
		LOG_ERR("Null pointer for angle output");
		return -EINVAL;
	}

	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}

	/* Get leg position */
	float leg_position[3];
	int ret = robot_data_get_leg_position(leg_num, leg_position);
	if (ret != 0) {
		LOG_ERR("Failed to get leg position for leg %d: %d", leg_num, ret);
		return ret;
	}

	/* Get leg configuration */
	const struct leg_config_t *leg_config = leg_config_get(leg_num);
	if (leg_config == NULL) {
		LOG_ERR("Failed to get leg config for leg %d", leg_num);
		return -EINVAL;
	}

	/* Calculate position relative to leg base (coxa joint) */
	float rel_x = leg_position[0] - (float)leg_config->x;
	float rel_y = leg_position[1] - (float)leg_config->y;
	float rel_z = leg_position[2] - (float)leg_config->z;

	/* Calculate new_x: distance from coxa joint to end-effector in XY plane */
	float new_x = sqrtf(rel_x * rel_x + rel_y * rel_y);
	new_x -= (float)leg_config->coxa_length;

	float new_z = rel_z;

	/* Law of cosines: c^2 = a^2 + b^2 - 2ab*cos(C) */
	/* Rearranged: cos(C) = (a^2 + b^2 - c^2) / (2ab) */
	float first_part = powf(new_x, 2.0f) + powf(new_z, 2.0f) - 
	                   powf((float)leg_config->femur_length, 2.0f) - 
	                   powf((float)leg_config->tibia_length, 2.0f);
	float second_part = 2.0f * (float)leg_config->tibia_length * (float)leg_config->femur_length;

	/* Avoid division by zero */
	if (second_part == 0.0f) {
		LOG_WRN("Division by zero in tibia calculation for leg %d, using epsilon", leg_num);
		second_part = 0.0001f;
	}

	float division = first_part / second_part;

	/* Clamp to valid range for acos */
	if (division < -1.0f) {
		division = -1.0f;
	} else if (division > 1.0f) {
		division = 1.0f;
	}

	float result = acosf(division);
	/* Invert tibia angle (joint rotates in opposite direction) */
	*angle = -result;

	return 0;
}

int kinematics_calculate_femur_angle(uint8_t leg_num, float tibia_angle, float *angle) {
	if (angle == NULL) {
		LOG_ERR("Null pointer for angle output");
		return -EINVAL;
	}

	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}

	/* Get leg position */
	float leg_position[3];
	int ret = robot_data_get_leg_position(leg_num, leg_position);
	if (ret != 0) {
		LOG_ERR("Failed to get leg position for leg %d: %d", leg_num, ret);
		return ret;
	}

	/* Get leg configuration */
	const struct leg_config_t *leg_config = leg_config_get(leg_num);
	if (leg_config == NULL) {
		LOG_ERR("Failed to get leg config for leg %d", leg_num);
		return -EINVAL;
	}

	/* Calculate position relative to leg base (coxa joint) */
	float rel_x = leg_position[0] - (float)leg_config->x;
	float rel_y = leg_position[1] - (float)leg_config->y;
	float rel_z = leg_position[2] - (float)leg_config->z;

	/* Calculate new_x: distance from coxa joint to end-effector in XY plane */
	float new_x = sqrtf(rel_x * rel_x + rel_y * rel_y);
	new_x -= (float)leg_config->coxa_length;

	float new_z = rel_z;

	/* Calculate intermediate values */
	float first_part = (float)leg_config->tibia_length * sinf(tibia_angle);
	float second_part = (float)leg_config->femur_length + 
	                    ((float)leg_config->tibia_length * cosf(tibia_angle));

	if (second_part == 0.0f) {
		/* Avoid division by zero */
		second_part = 0.0001f;
	}

	float B = atan2f(first_part, second_part);
	float A = atan2f(new_z, new_x);

	float result = A - B;
	/* Invert femur angle (joint rotates in opposite direction) */
	*angle = result;

	return 0;
}

int kinematics_calculate_coxa_angle(uint8_t leg_num, float *angle) {
	if (angle == NULL) {
		LOG_ERR("Null pointer for angle output");
		return -EINVAL;
	}

	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}

	/* Get leg position */
	float leg_position[3];
	int ret = robot_data_get_leg_position(leg_num, leg_position);
	if (ret != 0) {
		LOG_ERR("Failed to get leg position for leg %d: %d", leg_num, ret);
		return ret;
	}

	/* Get leg configuration */
	const struct leg_config_t *leg_config = leg_config_get(leg_num);
	if (leg_config == NULL) {
		LOG_ERR("Failed to get leg config for leg %d", leg_num);
		return -EINVAL;
	}

	/* Calculate position relative to leg base (coxa joint) */
	float rel_x = leg_position[0] - (float)leg_config->x;
	float rel_y = leg_position[1] - (float)leg_config->y;

	/* Calculate coxa angle using atan2 (relative to leg base) */
	/* Subtract leg rotation offset so coxa angle is relative to leg orientation */
	float result = atan2f(rel_y, rel_x);
	*angle = result - leg_config->rotation;

	/* Normalize angle to [-π, π] range to prevent angles outside servo limits */
	/* Use atan2(sin, cos) trick to normalize any angle */
	*angle = atan2f(sinf(*angle), cosf(*angle));

	return 0;
}

int kinematics_calculate_leg_angles(uint8_t leg_num, float angles[3]) {
	if (angles == NULL) {
		LOG_ERR("Null pointer for angles output");
		return -EINVAL;
	}

	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}

	/* Calculate in order: tibia first, then femur (depends on tibia), then coxa */
	int ret;

	/* Calculate tibia angle */
	ret = kinematics_calculate_tibia_angle(leg_num, &angles[2]);
	if (ret != 0) {
		LOG_ERR("Failed to calculate tibia angle for leg %d: %d", leg_num, ret);
		return ret;
	}

	/* Calculate femur angle (depends on tibia) */
	ret = kinematics_calculate_femur_angle(leg_num, angles[2], &angles[1]);
	if (ret != 0) {
		LOG_ERR("Failed to calculate femur angle for leg %d: %d", leg_num, ret);
		return ret;
	}

	/* Calculate coxa angle */
	ret = kinematics_calculate_coxa_angle(leg_num, &angles[0]);
	if (ret != 0) {
		LOG_ERR("Failed to calculate coxa angle for leg %d: %d", leg_num, ret);
		return ret;
	}

	return 0;
}

/* Forward Kinematics Functions */

int kinematics_calculate_leg_position_from_angles(uint8_t leg_num, 
                                                   float coxa_angle, 
                                                   float femur_angle, 
                                                   float tibia_angle, 
                                                   float position[3]) {
	if (position == NULL) {
		LOG_ERR("Null pointer for position output");
		return -EINVAL;
	}

	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}

	/* Get leg configuration */
	const struct leg_config_t *leg_config = leg_config_get(leg_num);
	if (leg_config == NULL) {
		LOG_ERR("Failed to get leg config for leg %d", leg_num);
		return -EINVAL;
	}

	/* Forward kinematics calculation:
	 * 1. Start at coxa joint position (leg_config->x, leg_config->y, leg_config->z)
	 * 2. Rotate by coxa_angle in XY plane and move forward by coxa_length
	 * 3. Rotate by femur_angle and move forward by femur_length
	 * 4. Rotate by tibia_angle and move forward by tibia_length
	 * 
	 * Note: coxa_angle is relative to leg rotation, so add leg rotation for global coordinates
	 */
	float coxa_angle_global = coxa_angle + leg_config->rotation;

	/* Calculate position after coxa joint (in XY plane) */
	float coxa_x = (float)leg_config->coxa_length * cosf(coxa_angle_global);
	float coxa_y = (float)leg_config->coxa_length * sinf(coxa_angle_global);

	/* Calculate position after femur joint (relative to coxa end) */
	/* The femur rotates in the plane defined by the coxa direction and Z axis */
	float femur_x = (float)leg_config->femur_length * cosf(femur_angle) * cosf(coxa_angle_global);
	float femur_y = (float)leg_config->femur_length * cosf(femur_angle) * sinf(coxa_angle_global);
	float femur_z = (float)leg_config->femur_length * sinf(femur_angle);

	/* Calculate position after tibia joint (relative to femur end) */
	/* The tibia continues in the same plane as the femur */
	float tibia_x = (float)leg_config->tibia_length * cosf(femur_angle + tibia_angle) * cosf(coxa_angle_global);
	float tibia_y = (float)leg_config->tibia_length * cosf(femur_angle + tibia_angle) * sinf(coxa_angle_global);
	float tibia_z = (float)leg_config->tibia_length * sinf(femur_angle + tibia_angle);

	/* Sum all components to get final end-effector position */
	position[0] = (float)leg_config->x + coxa_x + femur_x + tibia_x;
	position[1] = (float)leg_config->y + coxa_y + femur_y + tibia_y;
	position[2] = (float)leg_config->z + femur_z + tibia_z;

	return 0;
}

int kinematics_calculate_leg_position(uint8_t leg_num, const float angles[3], float position[3]) {
	if (angles == NULL) {
		LOG_ERR("Null pointer for angles input");
		return -EINVAL;
	}

	return kinematics_calculate_leg_position_from_angles(leg_num, 
	                                                     angles[0], /* coxa */
	                                                     angles[1], /* femur */
	                                                     angles[2], /* tibia */
	                                                     position);
}

