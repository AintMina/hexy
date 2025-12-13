#include "robot_data.h"
#include "servo_controller.h"
#include "dma_logger.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <errno.h>
#include <string.h>

LOG_MODULE_REGISTER(robot_data, LOG_LEVEL_INF);

/* Robot data structure - runtime state only, NOT stored in NVM */
struct robot_data_t {
	float servo_offsets[NUM_SERVO_CHANNELS];  /* Per-servo angle offsets in radians */
	float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
	float robot_delta_position[NUM_DIMENSIONS*2]; /* Acceleration and rotation */
};

/* Static instance */
static struct robot_data_t robot_data;
/* Robot log data structure - for logging ADC timestamp, ADC values, and servo angles */
static struct robot_log_data_t robot_log_data;
/* IMU data structure - for storing accelerometer and gyroscope readings */
static struct imu_data_t imu_data;

/* Mutexes for robot data, log data, and IMU data */
static struct k_mutex robot_data_mutex;
static struct k_mutex robot_log_data_mutex;
static struct k_mutex imu_data_mutex;


static bool initialized = false;

int robot_data_init(void) {
	if (initialized) {
		return 0;
	}

	/* Initialize mutexes */
	k_mutex_init(&robot_data_mutex);
	k_mutex_init(&robot_log_data_mutex);
	k_mutex_init(&imu_data_mutex);
	
	/* Initialize robot log data */
	memset(&robot_log_data, 0, sizeof(robot_log_data));

	/* Initialize IMU data */
	memset(&imu_data, 0, sizeof(imu_data));

	/* Initialize all data to zero */
	memset(&robot_data, 0, sizeof(robot_data));

	initialized = true;

	LOG_INF("Robot data module initialized");

	return 0;
}

/* Servo angles accessors */

int robot_data_get_all_servo_angles(float angles[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (angles == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_log_data_mutex, K_FOREVER);
	memcpy(angles, robot_log_data.servo_angles, sizeof(robot_log_data.servo_angles));
	k_mutex_unlock(&robot_log_data_mutex);

	return 0;
}

int robot_data_set_all_servo_angles(const float angles[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (angles == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_log_data_mutex, K_FOREVER);
	memcpy(robot_log_data.servo_angles, angles, sizeof(robot_log_data.servo_angles));
	k_mutex_unlock(&robot_log_data_mutex);

	return 0;
}

int robot_data_set_leg_servo_angles(uint8_t leg_num, const float angles[3]) {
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

	k_mutex_lock(&robot_log_data_mutex, K_FOREVER);
	robot_log_data.servo_angles[base_channel + 0] = angles[0];
	robot_log_data.servo_angles[base_channel + 1] = angles[1];
	robot_log_data.servo_angles[base_channel + 2] = angles[2];
	k_mutex_unlock(&robot_log_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	*offset_rad = robot_data.servo_offsets[channel];
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.servo_offsets[channel] = offset_rad;
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	memcpy(offsets, robot_data.servo_offsets, sizeof(robot_data.servo_offsets));
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	memcpy(robot_data.servo_offsets, offsets, sizeof(robot_data.servo_offsets));
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	offsets[0] = robot_data.servo_offsets[base_channel + 0];
	offsets[1] = robot_data.servo_offsets[base_channel + 1];
	offsets[2] = robot_data.servo_offsets[base_channel + 2];
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.servo_offsets[base_channel + 0] = offsets[0];
	robot_data.servo_offsets[base_channel + 1] = offsets[1];
	robot_data.servo_offsets[base_channel + 2] = offsets[2];
	k_mutex_unlock(&robot_data_mutex);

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

	/* Get angle from robot_log_data */
	k_mutex_lock(&robot_log_data_mutex, K_FOREVER);
	angle = robot_log_data.servo_angles[channel];
	k_mutex_unlock(&robot_log_data_mutex);

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	offset = robot_data.servo_offsets[channel];
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	position[0] = robot_data.leg_positions[leg_num][0];
	position[1] = robot_data.leg_positions[leg_num][1];
	position[2] = robot_data.leg_positions[leg_num][2];
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.leg_positions[leg_num][0] = position[0];
	robot_data.leg_positions[leg_num][1] = position[1];
	robot_data.leg_positions[leg_num][2] = position[2];
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	memcpy(positions, robot_data.leg_positions, sizeof(robot_data.leg_positions));
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	memcpy(robot_data.leg_positions, positions, sizeof(robot_data.leg_positions));
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	delta_position[0] = robot_data.robot_delta_position[0];
	delta_position[1] = robot_data.robot_delta_position[1];
	delta_position[2] = robot_data.robot_delta_position[2];
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	/* First 3 elements: acceleration (x, y, z) */
	delta_position[0] = robot_data.robot_delta_position[0];
	delta_position[1] = robot_data.robot_delta_position[1];
	delta_position[2] = robot_data.robot_delta_position[2];
	/* Next 3 elements: rotation (x, y, z) */
	delta_position[3] = robot_data.robot_delta_position[3];
	delta_position[4] = robot_data.robot_delta_position[4];
	delta_position[5] = robot_data.robot_delta_position[5];
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.robot_delta_position[0] = delta_position[0];
	robot_data.robot_delta_position[1] = delta_position[1];
	robot_data.robot_delta_position[2] = delta_position[2];
	k_mutex_unlock(&robot_data_mutex);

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

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	/* First 3 elements: acceleration (x, y, z) */
	robot_data.robot_delta_position[0] = delta_position[0];
	robot_data.robot_delta_position[1] = delta_position[1];
	robot_data.robot_delta_position[2] = delta_position[2];
	/* Next 3 elements: rotation (x, y, z) */
	robot_data.robot_delta_position[3] = delta_position[3];
	robot_data.robot_delta_position[4] = delta_position[4];
	robot_data.robot_delta_position[5] = delta_position[5];
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

/* ADC log data accessors */

int robot_data_set_adc_log_timestamp_and_values(uint32_t timestamp_ms, const float adc_values[NUM_ADC_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (adc_values == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_log_data_mutex, K_FOREVER);
	robot_log_data.timestamp_ms = timestamp_ms;
	memcpy(robot_log_data.adc_values, adc_values, sizeof(robot_log_data.adc_values));
	k_mutex_unlock(&robot_log_data_mutex);

	/* Trigger DMA transfer if logging is enabled */
	(void)dma_logger_trigger_transfer();

	return 0;
}

int robot_data_set_adc_log_servo_angles(const float servo_angles[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (servo_angles == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_log_data_mutex, K_FOREVER);
	memcpy(robot_log_data.servo_angles, servo_angles, sizeof(robot_log_data.servo_angles));
	k_mutex_unlock(&robot_log_data_mutex);

	return 0;
}

int robot_data_get_adc_log_data(struct robot_log_data_t *log_data) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (log_data == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_log_data_mutex, K_FOREVER);
	memcpy(log_data, &robot_log_data, sizeof(robot_log_data));
	k_mutex_unlock(&robot_log_data_mutex);

	return 0;
}

/* IMU data accessors */

int robot_data_set_imu_accel(uint32_t timestamp_ms, const int16_t accel[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (accel == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&imu_data_mutex, K_FOREVER);
	imu_data.timestamp_ms = timestamp_ms;
	imu_data.accel[0] = accel[0];
	imu_data.accel[1] = accel[1];
	imu_data.accel[2] = accel[2];
	k_mutex_unlock(&imu_data_mutex);

	return 0;
}

int robot_data_set_imu_gyro(uint32_t timestamp_ms, const int16_t gyro[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (gyro == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&imu_data_mutex, K_FOREVER);
	imu_data.timestamp_ms = timestamp_ms;
	imu_data.gyro[0] = gyro[0];
	imu_data.gyro[1] = gyro[1];
	imu_data.gyro[2] = gyro[2];
	k_mutex_unlock(&imu_data_mutex);

	return 0;
}

int robot_data_get_imu_data(struct imu_data_t *imu_data_out) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (imu_data_out == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&imu_data_mutex, K_FOREVER);
	memcpy(imu_data_out, &imu_data, sizeof(struct imu_data_t));
	k_mutex_unlock(&imu_data_mutex);

	return 0;
}

