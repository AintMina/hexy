#include "robot_data.h"
#include "servo_controller.h"
#include "dma_logger.h"
#include "gait.h"
#include "leg_config.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <errno.h>
#include <string.h>
#include <math.h>

LOG_MODULE_REGISTER(robot_data, LOG_LEVEL_INF);

/* Robot data structure - runtime state only, NOT stored in NVM */
struct robot_data_t {
	float servo_offsets[NUM_SERVO_CHANNELS];  /* Per-servo angle offsets in radians */
	float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
	float robot_delta_position[NUM_DIMENSIONS*2]; /* Acceleration and rotation */
	struct velocity_t velocity;  /* Current velocity (X, Y) */
	float acceleration[2];  /* Current acceleration (X, Y) - accumulates from MOVE commands */
	uint32_t gait_timestep_ms;  /* Gait update period in milliseconds */
	enum gait_type_e gait_selection;  /* Currently selected gait type */
	float gait_time;  /* Current time in gait cycle (0.0 to 1.0) */
	float friction;  /* Friction coefficient (>= 0.0) - reduces velocity over time */
	float max_velocity;  /* Maximum velocity magnitude */
	float gait_offsets[NUM_LEGS][3];  /* Gait home/rest positions for each leg [leg][X/Y/Z] */
	float step_height;  /* Step height in mm - controls how high legs lift during swing phase (Bezier arc height) */
	float walk_height;  /* Walk height in mm - controls how low the Bezier curve base is (base Z offset) */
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

	/* Initialize gait data to defaults */
	robot_data.velocity.X = 0.0f;
	robot_data.velocity.Y = 0.0f;
	robot_data.acceleration[0] = 0.0f;
	robot_data.acceleration[1] = 0.0f;
	robot_data.gait_timestep_ms = 50;  /* Default 50ms timestep */
	robot_data.gait_selection = GAIT_TRIPOD;  /* Default to tripod gait */
	robot_data.gait_time = 0.0f;
	robot_data.friction = 2.0f;  /* Default friction coefficient (200% per second = fast decay) */
	robot_data.max_velocity = 2.0f;  /* Default max velocity magnitude (lower for stability) */
	robot_data.step_height = 20.0f;  /* Default step height in mm (legs lift 20mm during swing) */
	robot_data.walk_height = 100.0f;  /* Default walk height in mm (base Z offset, matches old code's -100) */
	
	/* Initialize gait offsets to default home positions (leg extended straight down) */
	/* Matches old code: gait_offset_length = coxa_length + ((femur_length + tibia_length) / 2) */
	for (int i = 0; i < NUM_LEGS; i++) {
		const struct leg_config_t *leg_config = leg_config_get(i);
		if (leg_config != NULL) {
			/* Calculate gait offset length: coxa + half of (femur + tibia) */
			/* This positions the end-effector at approximately the middle of the leg's reach */
			float coxa_length = (float)leg_config->coxa_length;
			float femur_length = (float)leg_config->femur_length;
			float tibia_length = (float)leg_config->tibia_length;
			float gait_offset_length = coxa_length + ((femur_length + tibia_length) / 2.0f);
			
			/* Calculate home position: leg extends in direction of rotation by gait_offset_length */
			/* Note: walk_height is applied dynamically in gait calculation, not stored here */
			robot_data.gait_offsets[i][0] = leg_config->x + gait_offset_length * cosf(leg_config->rotation);
			robot_data.gait_offsets[i][1] = leg_config->y + gait_offset_length * sinf(leg_config->rotation);
			robot_data.gait_offsets[i][2] = leg_config->z;  /* Base Z position, walk_height applied in gait */
		} else {
			robot_data.gait_offsets[i][0] = 0.0f;
			robot_data.gait_offsets[i][1] = 0.0f;
			robot_data.gait_offsets[i][2] = 0.0f;
		}
	}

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

/* Gait-related data accessors */

int robot_data_get_velocity(struct velocity_t *velocity) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (velocity == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	velocity->X = robot_data.velocity.X;
	velocity->Y = robot_data.velocity.Y;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_velocity(const struct velocity_t *velocity) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (velocity == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.velocity.X = velocity->X;
	robot_data.velocity.Y = velocity->Y;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_get_acceleration(float acceleration[2]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (acceleration == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	acceleration[0] = robot_data.acceleration[0];
	acceleration[1] = robot_data.acceleration[1];
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_acceleration(const float acceleration[2]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (acceleration == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.acceleration[0] = acceleration[0];
	robot_data.acceleration[1] = acceleration[1];
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_add_acceleration(const float acceleration[2]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (acceleration == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.acceleration[0] += acceleration[0];
	robot_data.acceleration[1] += acceleration[1];
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_get_gait_timestep(uint32_t *timestep_ms) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (timestep_ms == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	*timestep_ms = robot_data.gait_timestep_ms;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_gait_timestep(uint32_t timestep_ms) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.gait_timestep_ms = timestep_ms;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_get_gait_selection(enum gait_type_e *gait) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (gait == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	*gait = robot_data.gait_selection;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_gait_selection(enum gait_type_e gait) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (gait >= NUM_GAITS) {
		LOG_ERR("Invalid gait type: %d (max: %d)", gait, NUM_GAITS - 1);
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.gait_selection = gait;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_get_gait_time(float *time) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (time == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	*time = robot_data.gait_time;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_gait_time(float time) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.gait_time = time;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

/* Friction and max velocity accessors */

int robot_data_get_friction(float *friction) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (friction == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	*friction = robot_data.friction;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_friction(float friction) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (friction < 0.0f) {
		LOG_ERR("Invalid friction value: %.3f (must be >= 0.0)", friction);
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.friction = friction;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_get_max_velocity(float *max_velocity) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (max_velocity == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	*max_velocity = robot_data.max_velocity;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_max_velocity(float max_velocity) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (max_velocity < 0.0f) {
		LOG_ERR("Invalid max velocity value: %.3f (must be >= 0.0)", max_velocity);
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.max_velocity = max_velocity;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

/* Gait offsets accessors */

int robot_data_get_gait_offset(uint8_t leg_num, float offset[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}
	if (offset == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	offset[0] = robot_data.gait_offsets[leg_num][0];
	offset[1] = robot_data.gait_offsets[leg_num][1];
	offset[2] = robot_data.gait_offsets[leg_num][2];
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_gait_offset(uint8_t leg_num, const float offset[3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (leg_num >= NUM_LEGS) {
		LOG_ERR("Invalid leg number: %d (max: %d)", leg_num, NUM_LEGS - 1);
		return -EINVAL;
	}
	if (offset == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.gait_offsets[leg_num][0] = offset[0];
	robot_data.gait_offsets[leg_num][1] = offset[1];
	robot_data.gait_offsets[leg_num][2] = offset[2];
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_get_all_gait_offsets(float offsets[NUM_LEGS][3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (offsets == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	memcpy(offsets, robot_data.gait_offsets, sizeof(robot_data.gait_offsets));
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

int robot_data_set_all_gait_offsets(const float offsets[NUM_LEGS][3]) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (offsets == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	memcpy(robot_data.gait_offsets, offsets, sizeof(robot_data.gait_offsets));
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

/* Walk height accessors */

float robot_data_get_walk_height(void) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return 0.0f;
	}

	float walk_height;
	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	walk_height = robot_data.walk_height;
	k_mutex_unlock(&robot_data_mutex);

	return walk_height;
}

int robot_data_set_walk_height(float walk_height) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (walk_height < 0.0f) {
		LOG_ERR("Invalid walk height value: %.3f (must be >= 0.0)", walk_height);
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.walk_height = walk_height;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

/* Step height accessors */

float robot_data_get_step_height(void) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return 0.0f;
	}

	float step_height;
	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	step_height = robot_data.step_height;
	k_mutex_unlock(&robot_data_mutex);

	return step_height;
}

int robot_data_set_step_height(float step_height) {
	if (!initialized) {
		LOG_ERR("Robot data module not initialized");
		return -EINVAL;
	}
	if (step_height < 0.0f) {
		LOG_ERR("Invalid step height value: %.3f (must be >= 0.0)", step_height);
		return -EINVAL;
	}

	k_mutex_lock(&robot_data_mutex, K_FOREVER);
	robot_data.step_height = step_height;
	k_mutex_unlock(&robot_data_mutex);

	return 0;
}

