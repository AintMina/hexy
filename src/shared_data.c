#include "shared_data.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>
#include <errno.h>
#include <string.h>

LOG_MODULE_REGISTER(shared_data, LOG_LEVEL_INF);

/* Shared data structure */
struct shared_data_t {
	float servo_angles[NUM_SERVO_CHANNELS];
	float servo_offsets[NUM_SERVO_CHANNELS];  /* Per-servo angle offsets in radians */
	float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
	float robot_delta_position[NUM_DIMENSIONS];
	/* Servo configuration */
	uint32_t servo_center_pulse_us;  /* Center pulse width in microseconds (0 degrees) */
	float servo_range_deg;            /* Servo range in degrees (e.g., 180, 270, 360) */
	float servo_pulse_range_per_rad; /* Pulse range per radian (us/rad) */
	/* ADC calibration data for converting ADC values to servo angles */
	int16_t adc_zero[NUM_SERVO_CHANNELS];     /* ADC value at zero angle (radians) */
	float adc_scale[NUM_SERVO_CHANNELS];      /* ADC units per radian (can be negative) */
};

/* Static instance */
static struct shared_data_t shared_data;

/* Separate mutexes for each data type */
static struct k_mutex servo_angles_mutex;
static struct k_mutex servo_offsets_mutex;
static struct k_mutex leg_positions_mutex;
static struct k_mutex robot_delta_mutex;
static struct k_mutex servo_config_mutex;
static struct k_mutex adc_calibration_mutex;
static struct k_mutex storage_mutex;

static bool initialized = false;

/* Flash storage definitions */
#define STORAGE_MAGIC 0x53484152  /* "SHAR" */
#define STORAGE_VERSION 6  /* Incremented to add ADC calibration data */
#define STORAGE_OFFSET 0  /* Store at beginning of data partition */

/* Storage header structure */
struct storage_header {
	uint32_t magic;
	uint32_t version;
	uint32_t crc32;  /* Simple checksum for data integrity */
};

/* Get data partition ID from device tree - use node label "data_partition" */
#define DATA_PARTITION_ID FIXED_PARTITION_ID(data_partition)

int shared_data_init_defaults(void) {
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	/* Initialize all servo angles to zero (center position) */
	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	memset(shared_data.servo_angles, 0, sizeof(shared_data.servo_angles));
	k_mutex_unlock(&servo_angles_mutex);

	/* Initialize all servo offsets to zero */
	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	memset(shared_data.servo_offsets, 0, sizeof(shared_data.servo_offsets));
	k_mutex_unlock(&servo_offsets_mutex);

	/* Initialize all leg positions to zero */
	k_mutex_lock(&leg_positions_mutex, K_FOREVER);
	memset(shared_data.leg_positions, 0, sizeof(shared_data.leg_positions));
	k_mutex_unlock(&leg_positions_mutex);

	/* Initialize robot delta position to zero */
	k_mutex_lock(&robot_delta_mutex, K_FOREVER);
	memset(shared_data.robot_delta_position, 0, sizeof(shared_data.robot_delta_position));
	k_mutex_unlock(&robot_delta_mutex);

	/* Initialize servo configuration defaults */
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	shared_data.servo_center_pulse_us = 1500;  /* Center pulse width in microseconds (0 degrees) */
	shared_data.servo_range_deg = 270.0f;      /* Servo range in degrees (270 = ±135 degrees) */
	/* Calculate pulse range per radian: (2500 - 500) / (270 * PI/180) = 2000 / 4.712 ≈ 424.6 */
	float servo_range_rad = shared_data.servo_range_deg * 3.14159f / 180.0f;
	shared_data.servo_pulse_range_per_rad = 2000.0f / servo_range_rad;
	k_mutex_unlock(&servo_config_mutex);

	/* Initialize ADC calibration defaults */
	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	/* Default: assume ADC value 2048 (midpoint of 12-bit ADC) at zero angle */
	/* Default scale: assume ±2048 ADC units for ±2.356 radians (270 degree range) */
	/* This gives: scale = 2048 / 2.356 ≈ 868.8 ADC units per radian */
	for (uint8_t i = 0; i < NUM_SERVO_CHANNELS; i++) {
		shared_data.adc_zero[i] = 2048;  /* ADC value at zero angle */
		shared_data.adc_scale[i] = 2048.0f / 2.356f;  /* ADC units per radian */
	}
	k_mutex_unlock(&adc_calibration_mutex);

	LOG_INF("Shared data defaults initialized");

	/* Save defaults to flash */
	ret = shared_data_save();
	if (ret != 0) {
		LOG_WRN("Failed to save defaults to flash: %d", ret);
		/* Continue anyway - defaults are set in memory */
	} else {
		LOG_INF("Shared data defaults saved to flash");
	}

	return 0;
}

int shared_data_init(void) {
	int ret;
	
	if (initialized) {
		return 0;
	}

	/* Initialize mutexes */
	k_mutex_init(&servo_angles_mutex);
	k_mutex_init(&servo_offsets_mutex);
	k_mutex_init(&leg_positions_mutex);
	k_mutex_init(&robot_delta_mutex);
	k_mutex_init(&servo_config_mutex);
	k_mutex_init(&adc_calibration_mutex);
	k_mutex_init(&storage_mutex);

	/* Initialize all data to zero (fallback if loading fails) */
	memset(&shared_data, 0, sizeof(shared_data));

	/* Mark as initialized before loading (load function checks this) */
	initialized = true;

	/* Try to load data from flash */
	ret = shared_data_load();
	if (ret == 0) {
		LOG_INF("Shared data module initialized and loaded from flash");
	} else {
		/* No valid data in flash, initialize defaults */
		LOG_INF("Shared data module initialized (no saved data found, using defaults)");
		ret = shared_data_init_defaults();
		if (ret != 0) {
			LOG_ERR("Failed to initialize defaults: %d", ret);
			return ret;
		}
	}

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

/* Servo offsets accessors */

int shared_data_get_servo_offset(uint8_t channel, float *offset_rad) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	*offset_rad = shared_data.servo_offsets[channel];
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int shared_data_set_servo_offset(uint8_t channel, float offset_rad) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid servo channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	shared_data.servo_offsets[channel] = offset_rad;
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int shared_data_get_all_servo_offsets(float offsets[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (offsets == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	memcpy(offsets, shared_data.servo_offsets, sizeof(shared_data.servo_offsets));
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int shared_data_set_all_servo_offsets(const float offsets[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (offsets == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	memcpy(shared_data.servo_offsets, offsets, sizeof(shared_data.servo_offsets));
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int shared_data_get_leg_servo_offsets(uint8_t leg_num, float offsets[3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	offsets[0] = shared_data.servo_offsets[base_channel + 0];
	offsets[1] = shared_data.servo_offsets[base_channel + 1];
	offsets[2] = shared_data.servo_offsets[base_channel + 2];
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int shared_data_set_leg_servo_offsets(uint8_t leg_num, const float offsets[3]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	shared_data.servo_offsets[base_channel + 0] = offsets[0];
	shared_data.servo_offsets[base_channel + 1] = offsets[1];
	shared_data.servo_offsets[base_channel + 2] = offsets[2];
	k_mutex_unlock(&servo_offsets_mutex);

	return 0;
}

int shared_data_get_effective_servo_angle(uint8_t channel, float *effective_angle_rad) {
	float angle, offset;
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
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
	angle = shared_data.servo_angles[channel];
	k_mutex_unlock(&servo_angles_mutex);

	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	offset = shared_data.servo_offsets[channel];
	k_mutex_unlock(&servo_offsets_mutex);

	*effective_angle_rad = angle + offset;

	return 0;
}

/* Servo configuration accessors */

int shared_data_get_servo_center_pulse(uint32_t *center_pulse_us) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (center_pulse_us == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*center_pulse_us = shared_data.servo_center_pulse_us;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int shared_data_set_servo_center_pulse(uint32_t center_pulse_us) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	shared_data.servo_center_pulse_us = center_pulse_us;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int shared_data_get_servo_range(float *range_deg) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (range_deg == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*range_deg = shared_data.servo_range_deg;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int shared_data_set_servo_range(float range_deg) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	if (range_deg <= 0.0f || range_deg > 360.0f) {
		LOG_ERR("Invalid servo range: %.1f (must be 0-360 degrees)", range_deg);
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	shared_data.servo_range_deg = range_deg;
	/* Recalculate pulse range per radian */
	float servo_range_rad = shared_data.servo_range_deg * 3.14159f / 180.0f;
	/* Use default pulse range of 2000us for full range */
	shared_data.servo_pulse_range_per_rad = 2000.0f / servo_range_rad;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int shared_data_get_servo_max_angle(float *max_angle_rad) {
	float range_deg;
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (max_angle_rad == NULL) {
		return -EINVAL;
	}

	ret = shared_data_get_servo_range(&range_deg);
	if (ret != 0) {
		return ret;
	}

	/* Calculate max angle from range: max = +range/2 */
	*max_angle_rad = (range_deg / 2.0f) * 3.14159f / 180.0f;

	return 0;
}

int shared_data_get_servo_min_angle(float *min_angle_rad) {
	float range_deg;
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (min_angle_rad == NULL) {
		return -EINVAL;
	}

	ret = shared_data_get_servo_range(&range_deg);
	if (ret != 0) {
		return ret;
	}

	/* Calculate min angle from range: min = -range/2 */
	*min_angle_rad = -(range_deg / 2.0f) * 3.14159f / 180.0f;

	return 0;
}

int shared_data_get_servo_pulse_range_per_rad(float *pulse_range_per_rad) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (pulse_range_per_rad == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*pulse_range_per_rad = shared_data.servo_pulse_range_per_rad;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int shared_data_set_servo_pulse_range_per_rad(float pulse_range_per_rad) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	shared_data.servo_pulse_range_per_rad = pulse_range_per_rad;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int shared_data_get_servo_min_pulse(uint32_t *min_pulse_us) {
	float range_deg, pulse_range_per_rad;
	uint32_t center_pulse;
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (min_pulse_us == NULL) {
		return -EINVAL;
	}

	/* Get all needed values */
	ret = shared_data_get_servo_center_pulse(&center_pulse);
	if (ret != 0) {
		return ret;
	}
	ret = shared_data_get_servo_range(&range_deg);
	if (ret != 0) {
		return ret;
	}
	ret = shared_data_get_servo_pulse_range_per_rad(&pulse_range_per_rad);
	if (ret != 0) {
		return ret;
	}

	/* Calculate: min_pulse = center - (range_rad * pulse_range_per_rad / 2) */
	float range_rad = range_deg * 3.14159f / 180.0f;
	float half_pulse_range = range_rad * pulse_range_per_rad / 2.0f;
	*min_pulse_us = (uint32_t)(center_pulse - half_pulse_range);

	return 0;
}

int shared_data_get_servo_max_pulse(uint32_t *max_pulse_us) {
	float range_deg, pulse_range_per_rad;
	uint32_t center_pulse;
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (max_pulse_us == NULL) {
		return -EINVAL;
	}

	/* Get all needed values */
	ret = shared_data_get_servo_center_pulse(&center_pulse);
	if (ret != 0) {
		return ret;
	}
	ret = shared_data_get_servo_range(&range_deg);
	if (ret != 0) {
		return ret;
	}
	ret = shared_data_get_servo_pulse_range_per_rad(&pulse_range_per_rad);
	if (ret != 0) {
		return ret;
	}

	/* Calculate: max_pulse = center + (range_rad * pulse_range_per_rad / 2) */
	float range_rad = range_deg * 3.14159f / 180.0f;
	float half_pulse_range = range_rad * pulse_range_per_rad / 2.0f;
	*max_pulse_us = (uint32_t)(center_pulse + half_pulse_range);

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

/* ADC calibration accessors */

int shared_data_get_adc_calibration(uint8_t channel, int16_t *adc_zero, float *adc_scale) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid ADC channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}
	if (adc_zero == NULL || adc_scale == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	*adc_zero = shared_data.adc_zero[channel];
	*adc_scale = shared_data.adc_scale[channel];
	k_mutex_unlock(&adc_calibration_mutex);

	return 0;
}

int shared_data_set_adc_calibration(uint8_t channel, int16_t adc_zero, float adc_scale) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid ADC channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}

	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	shared_data.adc_zero[channel] = adc_zero;
	shared_data.adc_scale[channel] = adc_scale;
	k_mutex_unlock(&adc_calibration_mutex);

	return 0;
}

int shared_data_get_all_adc_calibration(int16_t adc_zero[NUM_SERVO_CHANNELS], float adc_scale[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (adc_zero == NULL || adc_scale == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	memcpy(adc_zero, shared_data.adc_zero, sizeof(shared_data.adc_zero));
	memcpy(adc_scale, shared_data.adc_scale, sizeof(shared_data.adc_scale));
	k_mutex_unlock(&adc_calibration_mutex);

	return 0;
}

int shared_data_set_all_adc_calibration(const int16_t adc_zero[NUM_SERVO_CHANNELS], const float adc_scale[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (adc_zero == NULL || adc_scale == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	memcpy(shared_data.adc_zero, adc_zero, sizeof(shared_data.adc_zero));
	memcpy(shared_data.adc_scale, adc_scale, sizeof(shared_data.adc_scale));
	k_mutex_unlock(&adc_calibration_mutex);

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

/* Storage functions */

/**
 * @brief Simple CRC32 calculation (polynomial 0xEDB88320)
 */
static uint32_t calculate_crc32(const uint8_t *data, size_t len) {
	uint32_t crc = 0xFFFFFFFF;
	
	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int j = 0; j < 8; j++) {
			if (crc & 1) {
				crc = (crc >> 1) ^ 0xEDB88320;
			} else {
				crc >>= 1;
			}
		}
	}
	
	return ~crc;
}

int shared_data_save(void) {
	int ret;
	const struct flash_area *fa;
	const struct device *flash_dev;
	struct storage_header header;
	uint8_t write_buffer[sizeof(struct storage_header) + sizeof(struct shared_data_t)];
	size_t write_size;
	off_t offset;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&storage_mutex, K_FOREVER);

	/* Get flash area for data partition */
	ret = flash_area_open(DATA_PARTITION_ID, &fa);
	if (ret != 0) {
		LOG_ERR("Failed to open flash area: %d", ret);
		k_mutex_unlock(&storage_mutex);
		return ret;
	}

	flash_dev = flash_area_get_device(fa);
	if (flash_dev == NULL) {
		LOG_ERR("Failed to get flash device");
		flash_area_close(fa);
		k_mutex_unlock(&storage_mutex);
		return -ENODEV;
	}

	/* Lock all data mutexes to get a consistent snapshot */
	k_mutex_lock(&servo_angles_mutex, K_FOREVER);
	k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
	k_mutex_lock(&leg_positions_mutex, K_FOREVER);
	k_mutex_lock(&robot_delta_mutex, K_FOREVER);
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);

	/* Prepare header */
	header.magic = STORAGE_MAGIC;
	header.version = STORAGE_VERSION;
	
	/* Calculate CRC32 of the data */
	header.crc32 = calculate_crc32((const uint8_t *)&shared_data, sizeof(struct shared_data_t));

	/* Prepare write buffer: header + data */
	memcpy(write_buffer, &header, sizeof(struct storage_header));
	memcpy(write_buffer + sizeof(struct storage_header), &shared_data, sizeof(struct shared_data_t));
	write_size = sizeof(write_buffer);
	offset = STORAGE_OFFSET;

	/* Erase the sector(s) we need to write to - align to erase block size */
	/* Get erase block size from flash page info */
	struct flash_pages_info page_info;
	ret = flash_get_page_info_by_offs(flash_dev, offset, &page_info);
	if (ret != 0) {
		LOG_ERR("Failed to get flash page info: %d", ret);
		flash_area_close(fa);
		k_mutex_unlock(&adc_calibration_mutex);
		k_mutex_unlock(&servo_config_mutex);
		k_mutex_unlock(&robot_delta_mutex);
		k_mutex_unlock(&leg_positions_mutex);
		k_mutex_unlock(&servo_offsets_mutex);
		k_mutex_unlock(&servo_angles_mutex);
		k_mutex_unlock(&storage_mutex);
		return ret;
	}
	
	/* Align erase size to page size */
	size_t erase_size = ((write_size + page_info.size - 1) / page_info.size) * page_info.size;

	ret = flash_area_erase(fa, offset, erase_size);
	if (ret != 0) {
		LOG_ERR("Failed to erase flash area: %d", ret);
		flash_area_close(fa);
		k_mutex_unlock(&adc_calibration_mutex);
		k_mutex_unlock(&servo_config_mutex);
		k_mutex_unlock(&robot_delta_mutex);
		k_mutex_unlock(&leg_positions_mutex);
		k_mutex_unlock(&servo_offsets_mutex);
		k_mutex_unlock(&servo_angles_mutex);
		k_mutex_unlock(&storage_mutex);
		return ret;
	}

	/* Write data to flash */
	ret = flash_area_write(fa, offset, write_buffer, write_size);
	if (ret != 0) {
		LOG_ERR("Failed to write to flash area: %d", ret);
		flash_area_close(fa);
		k_mutex_unlock(&adc_calibration_mutex);
		k_mutex_unlock(&servo_config_mutex);
		k_mutex_unlock(&robot_delta_mutex);
		k_mutex_unlock(&leg_positions_mutex);
		k_mutex_unlock(&servo_offsets_mutex);
		k_mutex_unlock(&servo_angles_mutex);
		k_mutex_unlock(&storage_mutex);
		return ret;
	}

	flash_area_close(fa);
	
	/* Unlock data mutexes */
	k_mutex_unlock(&adc_calibration_mutex);
	k_mutex_unlock(&servo_config_mutex);
	k_mutex_unlock(&robot_delta_mutex);
	k_mutex_unlock(&leg_positions_mutex);
	k_mutex_unlock(&servo_offsets_mutex);
	k_mutex_unlock(&servo_angles_mutex);
	
	k_mutex_unlock(&storage_mutex);

	LOG_INF("Shared data saved to flash");
	return 0;
}

int shared_data_load(void) {
	int ret;
	const struct flash_area *fa;
	struct storage_header header;
	struct shared_data_t loaded_data;
	uint32_t calculated_crc;
	off_t offset;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&storage_mutex, K_FOREVER);

	/* Get flash area for data partition */
	ret = flash_area_open(DATA_PARTITION_ID, &fa);
	if (ret != 0) {
		LOG_ERR("Failed to open flash area: %d", ret);
		k_mutex_unlock(&storage_mutex);
		return ret;
	}

	offset = STORAGE_OFFSET;

	/* Read header */
	ret = flash_area_read(fa, offset, &header, sizeof(struct storage_header));
	if (ret != 0) {
		LOG_ERR("Failed to read header from flash: %d", ret);
		flash_area_close(fa);
		k_mutex_unlock(&storage_mutex);
		return ret;
	}

	/* Validate magic number */
	if (header.magic != STORAGE_MAGIC) {
		LOG_WRN("Invalid magic number in stored data (0x%08X), data may be uninitialized", header.magic);
		flash_area_close(fa);
		k_mutex_unlock(&storage_mutex);
		return -EINVAL;
	}

	/* Check version - allow loading from version 1 (without offsets) */
	if (header.version > STORAGE_VERSION) {
		LOG_WRN("Version mismatch: stored=%d, expected=%d", header.version, STORAGE_VERSION);
		flash_area_close(fa);
		k_mutex_unlock(&storage_mutex);
		return -EINVAL;
	}
	
	/* If loading from version 1, initialize offsets to zero */
	bool is_v1 = (header.version == 1);
	bool is_v2_or_v3 = (header.version == 2 || header.version == 3);
	bool is_v4 = (header.version == 4);
	bool is_v5 = (header.version == 5);

	/* For version 1, we need to handle the smaller structure */
	if (is_v1) {
		/* Version 1 structure (without offsets) */
		struct {
			float servo_angles[NUM_SERVO_CHANNELS];
			float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
			float robot_delta_position[NUM_DIMENSIONS];
		} v1_data;
		
		/* Read v1 data */
		ret = flash_area_read(fa, offset + sizeof(struct storage_header), 
		                      &v1_data, sizeof(v1_data));
		if (ret != 0) {
			LOG_ERR("Failed to read v1 data from flash: %d", ret);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return ret;
		}
		
		/* Verify CRC32 for v1 data */
		calculated_crc = calculate_crc32((const uint8_t *)&v1_data, sizeof(v1_data));
		if (calculated_crc != header.crc32) {
			LOG_ERR("CRC32 mismatch: stored=0x%08X, calculated=0x%08X", header.crc32, calculated_crc);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return -EINVAL;
		}
		
		/* Copy v1 data and initialize offsets to zero */
		k_mutex_lock(&servo_angles_mutex, K_FOREVER);
		k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
		k_mutex_lock(&leg_positions_mutex, K_FOREVER);
		k_mutex_lock(&robot_delta_mutex, K_FOREVER);
		k_mutex_lock(&servo_config_mutex, K_FOREVER);
		k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
		
		memcpy(shared_data.servo_angles, v1_data.servo_angles, sizeof(v1_data.servo_angles));
		memcpy(shared_data.leg_positions, v1_data.leg_positions, sizeof(v1_data.leg_positions));
		memcpy(shared_data.robot_delta_position, v1_data.robot_delta_position, sizeof(v1_data.robot_delta_position));
		memset(shared_data.servo_offsets, 0, sizeof(shared_data.servo_offsets));  /* Initialize offsets to zero */
		/* Initialize servo config to defaults */
		shared_data.servo_center_pulse_us = 1500;
		shared_data.servo_range_deg = 270.0f;  /* 270 degrees = ±135 degrees */
		float servo_range_rad = shared_data.servo_range_deg * 3.14159f / 180.0f;
		shared_data.servo_pulse_range_per_rad = 2000.0f / servo_range_rad;
		/* Initialize ADC calibration to defaults */
		for (uint8_t i = 0; i < NUM_SERVO_CHANNELS; i++) {
			shared_data.adc_zero[i] = 2048;
			shared_data.adc_scale[i] = 2048.0f / 2.356f;
		}
		
		k_mutex_unlock(&adc_calibration_mutex);
		k_mutex_unlock(&servo_config_mutex);
		k_mutex_unlock(&robot_delta_mutex);
		k_mutex_unlock(&leg_positions_mutex);
		k_mutex_unlock(&servo_offsets_mutex);
		k_mutex_unlock(&servo_angles_mutex);
	} else if (is_v2_or_v3) {
		/* Version 2-3 structure (with offsets, but without servo config) */
		struct {
			float servo_angles[NUM_SERVO_CHANNELS];
			float servo_offsets[NUM_SERVO_CHANNELS];
			float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
			float robot_delta_position[NUM_DIMENSIONS];
		} v2_v3_data;
		
		/* Read v2/v3 data */
		ret = flash_area_read(fa, offset + sizeof(struct storage_header), 
		                      &v2_v3_data, sizeof(v2_v3_data));
		if (ret != 0) {
			LOG_ERR("Failed to read v2/v3 data from flash: %d", ret);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return ret;
		}
		
		/* Verify CRC32 for v2/v3 data */
		calculated_crc = calculate_crc32((const uint8_t *)&v2_v3_data, sizeof(v2_v3_data));
		if (calculated_crc != header.crc32) {
			LOG_ERR("CRC32 mismatch: stored=0x%08X, calculated=0x%08X", header.crc32, calculated_crc);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return -EINVAL;
		}
		
		/* Copy v2/v3 data and initialize servo config to defaults */
		k_mutex_lock(&servo_angles_mutex, K_FOREVER);
		k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
		k_mutex_lock(&leg_positions_mutex, K_FOREVER);
		k_mutex_lock(&robot_delta_mutex, K_FOREVER);
		k_mutex_lock(&servo_config_mutex, K_FOREVER);
		k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
		
		memcpy(shared_data.servo_angles, v2_v3_data.servo_angles, sizeof(v2_v3_data.servo_angles));
		memcpy(shared_data.servo_offsets, v2_v3_data.servo_offsets, sizeof(v2_v3_data.servo_offsets));
		memcpy(shared_data.leg_positions, v2_v3_data.leg_positions, sizeof(v2_v3_data.leg_positions));
		memcpy(shared_data.robot_delta_position, v2_v3_data.robot_delta_position, sizeof(v2_v3_data.robot_delta_position));
		/* Initialize servo config to defaults */
		shared_data.servo_center_pulse_us = 1500;
		shared_data.servo_range_deg = 270.0f;  /* 270 degrees = ±135 degrees */
		float servo_range_rad = shared_data.servo_range_deg * 3.14159f / 180.0f;
		shared_data.servo_pulse_range_per_rad = 2000.0f / servo_range_rad;
		/* Initialize ADC calibration to defaults */
		for (uint8_t i = 0; i < NUM_SERVO_CHANNELS; i++) {
			shared_data.adc_zero[i] = 2048;
			shared_data.adc_scale[i] = 2048.0f / 2.356f;
		}
		
		k_mutex_unlock(&adc_calibration_mutex);
		k_mutex_unlock(&servo_config_mutex);
		k_mutex_unlock(&robot_delta_mutex);
		k_mutex_unlock(&leg_positions_mutex);
		k_mutex_unlock(&servo_offsets_mutex);
		k_mutex_unlock(&servo_angles_mutex);
	} else if (is_v4) {
		/* Version 4 structure (with offsets and servo config using min/max angles) */
		/* Need to migrate to version 5 (using range) */
		struct {
			float servo_angles[NUM_SERVO_CHANNELS];
			float servo_offsets[NUM_SERVO_CHANNELS];
			float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
			float robot_delta_position[NUM_DIMENSIONS];
			uint32_t servo_center_pulse_us;
			float servo_max_angle_rad;
			float servo_min_angle_rad;
			float servo_pulse_range_per_rad;
		} v4_data;
		
		/* Read v4 data */
		ret = flash_area_read(fa, offset + sizeof(struct storage_header), 
		                      &v4_data, sizeof(v4_data));
		if (ret != 0) {
			LOG_ERR("Failed to read v4 data from flash: %d", ret);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return ret;
		}
		
		/* Verify CRC32 for v4 data */
		calculated_crc = calculate_crc32((const uint8_t *)&v4_data, sizeof(v4_data));
		if (calculated_crc != header.crc32) {
			LOG_ERR("CRC32 mismatch: stored=0x%08X, calculated=0x%08X", header.crc32, calculated_crc);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return -EINVAL;
		}
		
		/* Copy v4 data and convert min/max angles to range */
		k_mutex_lock(&servo_angles_mutex, K_FOREVER);
		k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
		k_mutex_lock(&leg_positions_mutex, K_FOREVER);
		k_mutex_lock(&robot_delta_mutex, K_FOREVER);
		k_mutex_lock(&servo_config_mutex, K_FOREVER);
		k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
		
		memcpy(shared_data.servo_angles, v4_data.servo_angles, sizeof(v4_data.servo_angles));
		memcpy(shared_data.servo_offsets, v4_data.servo_offsets, sizeof(v4_data.servo_offsets));
		memcpy(shared_data.leg_positions, v4_data.leg_positions, sizeof(v4_data.leg_positions));
		memcpy(shared_data.robot_delta_position, v4_data.robot_delta_position, sizeof(v4_data.robot_delta_position));
		shared_data.servo_center_pulse_us = v4_data.servo_center_pulse_us;
		shared_data.servo_pulse_range_per_rad = v4_data.servo_pulse_range_per_rad;
		/* Convert min/max angles to range */
		float angle_range_rad = v4_data.servo_max_angle_rad - v4_data.servo_min_angle_rad;
		shared_data.servo_range_deg = angle_range_rad * 180.0f / 3.14159f;
		/* Initialize ADC calibration to defaults */
		for (uint8_t i = 0; i < NUM_SERVO_CHANNELS; i++) {
			shared_data.adc_zero[i] = 2048;
			shared_data.adc_scale[i] = 2048.0f / 2.356f;
		}
		
		k_mutex_unlock(&adc_calibration_mutex);
		k_mutex_unlock(&servo_config_mutex);
		k_mutex_unlock(&robot_delta_mutex);
		k_mutex_unlock(&leg_positions_mutex);
		k_mutex_unlock(&servo_offsets_mutex);
		k_mutex_unlock(&servo_angles_mutex);
	} else if (is_v5) {
		/* Version 5 structure (with offsets and servo config using range, but without ADC calibration) */
		struct {
			float servo_angles[NUM_SERVO_CHANNELS];
			float servo_offsets[NUM_SERVO_CHANNELS];
			float leg_positions[NUM_LEGS][NUM_DIMENSIONS];
			float robot_delta_position[NUM_DIMENSIONS];
			uint32_t servo_center_pulse_us;
			float servo_range_deg;
			float servo_pulse_range_per_rad;
		} v5_data;
		
		/* Read v5 data */
		ret = flash_area_read(fa, offset + sizeof(struct storage_header), 
		                      &v5_data, sizeof(v5_data));
		if (ret != 0) {
			LOG_ERR("Failed to read v5 data from flash: %d", ret);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return ret;
		}
		
		/* Verify CRC32 for v5 data */
		calculated_crc = calculate_crc32((const uint8_t *)&v5_data, sizeof(v5_data));
		if (calculated_crc != header.crc32) {
			LOG_ERR("CRC32 mismatch: stored=0x%08X, calculated=0x%08X", header.crc32, calculated_crc);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return -EINVAL;
		}
		
		/* Copy v5 data and initialize ADC calibration to defaults */
		k_mutex_lock(&servo_angles_mutex, K_FOREVER);
		k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
		k_mutex_lock(&leg_positions_mutex, K_FOREVER);
		k_mutex_lock(&robot_delta_mutex, K_FOREVER);
		k_mutex_lock(&servo_config_mutex, K_FOREVER);
		k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
		
		memcpy(shared_data.servo_angles, v5_data.servo_angles, sizeof(v5_data.servo_angles));
		memcpy(shared_data.servo_offsets, v5_data.servo_offsets, sizeof(v5_data.servo_offsets));
		memcpy(shared_data.leg_positions, v5_data.leg_positions, sizeof(v5_data.leg_positions));
		memcpy(shared_data.robot_delta_position, v5_data.robot_delta_position, sizeof(v5_data.robot_delta_position));
		shared_data.servo_center_pulse_us = v5_data.servo_center_pulse_us;
		shared_data.servo_range_deg = v5_data.servo_range_deg;
		shared_data.servo_pulse_range_per_rad = v5_data.servo_pulse_range_per_rad;
		/* Initialize ADC calibration to defaults */
		for (uint8_t i = 0; i < NUM_SERVO_CHANNELS; i++) {
			shared_data.adc_zero[i] = 2048;
			shared_data.adc_scale[i] = 2048.0f / 2.356f;
		}
		
		k_mutex_unlock(&adc_calibration_mutex);
		k_mutex_unlock(&servo_config_mutex);
		k_mutex_unlock(&robot_delta_mutex);
		k_mutex_unlock(&leg_positions_mutex);
		k_mutex_unlock(&servo_offsets_mutex);
		k_mutex_unlock(&servo_angles_mutex);
	} else {
		/* Version 6+ structure (with offsets, servo config using range, and ADC calibration) */
		/* Read data */
		ret = flash_area_read(fa, offset + sizeof(struct storage_header), 
		                      &loaded_data, sizeof(struct shared_data_t));
		if (ret != 0) {
			LOG_ERR("Failed to read data from flash: %d", ret);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return ret;
		}
		
		/* Verify CRC32 */
		calculated_crc = calculate_crc32((const uint8_t *)&loaded_data, sizeof(struct shared_data_t));
		if (calculated_crc != header.crc32) {
			LOG_ERR("CRC32 mismatch: stored=0x%08X, calculated=0x%08X", header.crc32, calculated_crc);
			flash_area_close(fa);
			k_mutex_unlock(&storage_mutex);
			return -EINVAL;
		}

		/* Data is valid, copy to shared_data with all mutexes locked */
		k_mutex_lock(&servo_angles_mutex, K_FOREVER);
		k_mutex_lock(&servo_offsets_mutex, K_FOREVER);
		k_mutex_lock(&leg_positions_mutex, K_FOREVER);
		k_mutex_lock(&robot_delta_mutex, K_FOREVER);
		k_mutex_lock(&servo_config_mutex, K_FOREVER);
		k_mutex_lock(&adc_calibration_mutex, K_FOREVER);

		memcpy(&shared_data, &loaded_data, sizeof(struct shared_data_t));

		k_mutex_unlock(&adc_calibration_mutex);
		k_mutex_unlock(&servo_config_mutex);
		k_mutex_unlock(&robot_delta_mutex);
		k_mutex_unlock(&leg_positions_mutex);
		k_mutex_unlock(&servo_offsets_mutex);
		k_mutex_unlock(&servo_angles_mutex);
	}

	flash_area_close(fa);
	k_mutex_unlock(&storage_mutex);

	LOG_INF("Shared data loaded from flash");
	return 0;
}

