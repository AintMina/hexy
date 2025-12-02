#include "robot_data.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <errno.h>
#include <string.h>

LOG_MODULE_REGISTER(robot_data, LOG_LEVEL_INF);

/* Robot data structure - runtime state only, NOT stored in NVM */
struct robot_data_t {
	float servo_angles[NUM_SERVO_CHANNELS];
	float servo_offsets[NUM_SERVO_CHANNELS];  /* Per-servo angle offsets in radians */
	float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
	float robot_delta_position[NUM_DIMENSIONS*2]; /* Acceleration and rotation */
};

/* Static instance */
static struct robot_data_t robot_data;

/* Separate mutexes for each data type */
static struct k_mutex servo_angles_mutex;
static struct k_mutex servo_offsets_mutex;
static struct k_mutex leg_positions_mutex;
static struct k_mutex robot_delta_mutex;

static bool initialized = false;

int robot_data_init(void) {
	if (initialized) {
		return 0;
	}

	/* Initialize mutexes */
	k_mutex_init(&servo_angles_mutex);
	k_mutex_init(&servo_offsets_mutex);
	k_mutex_init(&leg_positions_mutex);
	k_mutex_init(&robot_delta_mutex);

	/* Initialize all data to zero */
	memset(&robot_data, 0, sizeof(robot_data));

	initialized = true;

	LOG_INF("Robot data module initialized");

	return 0;
}

/* Servo angles accessors */

int robot_data_get_servo_angles(float angles[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (angles == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	memcpy(angles, robot_data.servo_angles, sizeof(robot_data.servo_angles));
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int robot_data_set_servo_angles(const float angles[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (angles == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	memcpy(robot_data.servo_angles, angles, sizeof(robot_data.servo_angles));
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int robot_data_get_leg_angles(uint8_t leg_num, float angles[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}
	if (angles == NULL) {
		return -EINVAL;
	}

	/* Each leg has 3 servos: leg 0 = servos 0-2, leg 1 = servos 3-5, etc. */
	uint8_t base_channel = leg_num * 3;

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	angles[0] = robot_data.servo_angles[base_channel + 0];
	angles[1] = robot_data.servo_angles[base_channel + 1];
	angles[2] = robot_data.servo_angles[base_channel + 2];
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int robot_data_set_leg_angles(uint8_t leg_num, const float angles[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}
	if (angles == NULL) {
		return -EINVAL;
	}

	/* Each leg has 3 servos: leg 0 = servos 0-2, leg 1 = servos 3-5, etc. */
	uint8_t base_channel = leg_num * 3;

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	robot_data.servo_angles[base_channel + 0] = angles[0];
	robot_data.servo_angles[base_channel + 1] = angles[1];
	robot_data.servo_angles[base_channel + 2] = angles[2];
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int robot_data_get_servo_angle(uint8_t channel, float *angle_rad) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid servo channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}
	if (angle_rad == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	*angle_rad = robot_data.servo_angles[channel];
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int robot_data_set_servo_angle(uint8_t channel, float angle_rad) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid servo channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	robot_data.servo_angles[channel] = angle_rad;
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

/* Servo offsets accessors */

int robot_data_get_servo_offset(uint8_t channel, float *offset_rad) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid servo channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}
	if (offset_rad == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	*offset_rad = robot_data.servo_offsets[channel];
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int robot_data_set_servo_offset(uint8_t channel, float offset_rad) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid servo channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	robot_data.servo_offsets[channel] = offset_rad;
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int robot_data_get_all_servo_offsets(float offsets[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (offsets == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	memcpy(offsets, robot_data.servo_offsets, sizeof(robot_data.servo_offsets));
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int robot_data_set_all_servo_offsets(const float offsets[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (offsets == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	memcpy(robot_data.servo_offsets, offsets, sizeof(robot_data.servo_offsets));
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int robot_data_get_leg_servo_offsets(uint8_t leg_num, float offsets[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}
	if (offsets == NULL) {
		return -EINVAL;
	}

	/* Each leg has 3 servos: leg 0 = servos 0-2, leg 1 = servos 3-5, etc. */
	uint8_t base_channel = leg_num * 3;

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	offsets[0] = robot_data.servo_offsets[base_channel + 0];
	offsets[1] = robot_data.servo_offsets[base_channel + 1];
	offsets[2] = robot_data.servo_offsets[base_channel + 2];
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int robot_data_set_leg_servo_offsets(uint8_t leg_num, const float offsets[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}
	if (offsets == NULL) {
		return -EINVAL;
	}

	/* Each leg has 3 servos: leg 0 = servos 0-2, leg 1 = servos 3-5, etc. */
	uint8_t base_channel = leg_num * 3;

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	robot_data.servo_offsets[base_channel + 0] = offsets[0];
	robot_data.servo_offsets[base_channel + 1] = offsets[1];
	robot_data.servo_offsets[base_channel + 2] = offsets[2];
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int robot_data_get_effective_servo_angle(uint8_t channel, float *effective_angle_rad) {
	float angle, offset;

	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid servo channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}
	if (effective_angle_rad == NULL) {
		return -EINVAL;
	}

	/* Get both angle and offset (lock both mutexes) */
	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	angle = robot_data.servo_angles[channel];
	k_mutex_unlock(&servo_angles_mutex);

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	offset = robot_data.servo_offsets[channel];
	k_mutex_unlock(&servo_offsets_mutex);

	*effective_angle_rad = angle + offset;

	return 0;
}

/* Leg positions accessors */

int robot_data_get_leg_position(uint8_t leg_num, float position[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}
	if (position == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&leg_positions_mutex, K_FOREVER);
	position[0] = robot_data.leg_positions[leg_num][0];
	position[1] = robot_data.leg_positions[leg_num][1];
	position[2] = robot_data.leg_positions[leg_num][2];
	k_mutex_unlock(&leg_positions_mutex);

	return 0;
}

int robot_data_set_leg_position(uint8_t leg_num, const float position[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}
	if (position == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&leg_positions_mutex, K_FOREVER);
	robot_data.leg_positions[leg_num][0] = position[0];
	robot_data.leg_positions[leg_num][1] = position[1];
	robot_data.leg_positions[leg_num][2] = position[2];
	k_mutex_unlock(&leg_positions_mutex);

	return 0;
}

int robot_data_get_all_leg_positions(float positions[NUM_LEGS][3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (positions == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&leg_positions_mutex, K_FOREVER);
	memcpy(positions, robot_data.leg_positions, sizeof(robot_data.leg_positions));
	k_mutex_unlock(&leg_positions_mutex);

	return 0;
}

int robot_data_set_all_leg_positions(const float positions[NUM_LEGS][3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (positions == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&leg_positions_mutex, K_FOREVER);
	memcpy(robot_data.leg_positions, positions, sizeof(robot_data.leg_positions));
	k_mutex_unlock(&leg_positions_mutex);

	return 0;
}

/* Robot delta position accessors */

int robot_data_get_robot_delta_position(float delta_position[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (delta_position == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_delta_mutex, K_FOREVER);
	delta_position[0] = robot_data.robot_delta_position[0];
	delta_position[1] = robot_data.robot_delta_position[1];
	delta_position[2] = robot_data.robot_delta_position[2];
	k_mutex_unlock(&robot_delta_mutex);

	return 0;
}

int robot_data_get_robot_delta_position_full(float delta_position[6]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (delta_position == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_delta_mutex, K_FOREVER);
	/* First 3 elements: acceleration (x, y, z) */
	delta_position[0] = robot_data.robot_delta_position[0];
	delta_position[1] = robot_data.robot_delta_position[1];
	delta_position[2] = robot_data.robot_delta_position[2];
	/* Next 3 elements: rotation (x, y, z) */
	delta_position[3] = robot_data.robot_delta_position[3];
	delta_position[4] = robot_data.robot_delta_position[4];
	delta_position[5] = robot_data.robot_delta_position[5];
	k_mutex_unlock(&robot_delta_mutex);

	return 0;
}

int robot_data_set_robot_delta_position(const float delta_position[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (delta_position == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_delta_mutex, K_FOREVER);
	robot_data.robot_delta_position[0] = delta_position[0];
	robot_data.robot_delta_position[1] = delta_position[1];
	robot_data.robot_delta_position[2] = delta_position[2];
	k_mutex_unlock(&robot_delta_mutex);

	return 0;
}

int robot_data_set_robot_delta_position_full(const float delta_position[6]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (delta_position == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_delta_mutex, K_FOREVER);
	/* First 3 elements: acceleration (x, y, z) */
	robot_data.robot_delta_position[0] = delta_position[0];
	robot_data.robot_delta_position[1] = delta_position[1];
	robot_data.robot_delta_position[2] = delta_position[2];
	/* Next 3 elements: rotation (x, y, z) */
	robot_data.robot_delta_position[3] = delta_position[3];
	robot_data.robot_delta_position[4] = delta_position[4];
	robot_data.robot_delta_position[5] = delta_position[5];
	k_mutex_unlock(&robot_delta_mutex);

	return 0;
}

