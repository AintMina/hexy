#include "shared_data.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <errno.h>
#include <string.h>

LOG_MODULE_REGISTER(shared_data, LOG_LEVEL_INF);

/* Shared data structure */
struct shared_data_t {
	float servo_angles[NUM_SERVO_CHANNELS];
	float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
	float robot_delta_position[NUM_DIMENSIONS];
};

/* Static instance */
static struct shared_data_t shared_data;

/* Separate mutexes for each data type */
static struct k_mutex servo_angles_mutex;
static struct k_mutex leg_positions_mutex;
static struct k_mutex robot_delta_mutex;

static bool initialized = false;

int shared_data_init(void) {
	if (initialized) {
		return 0;
	}

	/* Initialize mutexes */
	k_mutex_init(&servo_angles_mutex);
	k_mutex_init(&leg_positions_mutex);
	k_mutex_init(&robot_delta_mutex);

	/* Initialize all data to zero */
	memset(&shared_data, 0, sizeof(shared_data));

	initialized = true;
	LOG_INF("Shared data module initialized");

	return 0;
}

/* Servo angles accessors */

int shared_data_get_servo_angles(float angles[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (angles == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	memcpy(angles, shared_data.servo_angles, sizeof(shared_data.servo_angles));
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int shared_data_set_servo_angles(const float angles[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (angles == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	memcpy(shared_data.servo_angles, angles, sizeof(shared_data.servo_angles));
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int shared_data_get_leg_angles(uint8_t leg_num, float angles[3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	angles[0] = shared_data.servo_angles[base_channel + 0];
	angles[1] = shared_data.servo_angles[base_channel + 1];
	angles[2] = shared_data.servo_angles[base_channel + 2];
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int shared_data_set_leg_angles(uint8_t leg_num, const float angles[3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	shared_data.servo_angles[base_channel + 0] = angles[0];
	shared_data.servo_angles[base_channel + 1] = angles[1];
	shared_data.servo_angles[base_channel + 2] = angles[2];
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int shared_data_get_servo_angle(uint8_t channel, float *angle_rad) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	*angle_rad = shared_data.servo_angles[channel];
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

int shared_data_set_servo_angle(uint8_t channel, float angle_rad) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid servo channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}

	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	shared_data.servo_angles[channel] = angle_rad;
	k_mutex_unlock(&servo_angles_mutex);

	return 0;
}

/* Leg positions accessors */

int shared_data_get_leg_position(uint8_t leg_num, float position[3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	position[0] = shared_data.leg_positions[leg_num][0];
	position[1] = shared_data.leg_positions[leg_num][1];
	position[2] = shared_data.leg_positions[leg_num][2];
	k_mutex_unlock(&leg_positions_mutex);

	return 0;
}

int shared_data_set_leg_position(uint8_t leg_num, const float position[3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	shared_data.leg_positions[leg_num][0] = position[0];
	shared_data.leg_positions[leg_num][1] = position[1];
	shared_data.leg_positions[leg_num][2] = position[2];
	k_mutex_unlock(&leg_positions_mutex);

	return 0;
}

int shared_data_get_all_leg_positions(float positions[NUM_LEGS][3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (positions == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&leg_positions_mutex, K_FOREVER);
	memcpy(positions, shared_data.leg_positions, sizeof(shared_data.leg_positions));
	k_mutex_unlock(&leg_positions_mutex);

	return 0;
}

int shared_data_set_all_leg_positions(const float positions[NUM_LEGS][3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (positions == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&leg_positions_mutex, K_FOREVER);
	memcpy(shared_data.leg_positions, positions, sizeof(shared_data.leg_positions));
	k_mutex_unlock(&leg_positions_mutex);

	return 0;
}

/* Robot delta position accessors */

int shared_data_get_robot_delta_position(float delta_position[3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (delta_position == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_delta_mutex, K_FOREVER);
	delta_position[0] = shared_data.robot_delta_position[0];
	delta_position[1] = shared_data.robot_delta_position[1];
	delta_position[2] = shared_data.robot_delta_position[2];
	k_mutex_unlock(&robot_delta_mutex);

	return 0;
}

int shared_data_set_robot_delta_position(const float delta_position[3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (delta_position == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_delta_mutex, K_FOREVER);
	shared_data.robot_delta_position[0] = delta_position[0];
	shared_data.robot_delta_position[1] = delta_position[1];
	shared_data.robot_delta_position[2] = delta_position[2];
	k_mutex_unlock(&robot_delta_mutex);

	return 0;
}

