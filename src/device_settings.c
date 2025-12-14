#include "device_settings.h"
#include "gait.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>
#include <errno.h>
#include <string.h>

LOG_MODULE_REGISTER(device_settings, LOG_LEVEL_INF);

/* Shared data structure - only persistent configuration data (stored in NVM) */
struct device_settings_t {
	/* Servo configuration */
	uint32_t servo_center_pulse_us;  /* Center pulse width in microseconds (0 degrees) */
	float servo_range_deg;            /* Servo range in degrees (e.g., 180, 270, 360) */
	float servo_pulse_range_per_rad; /* Pulse range per radian (us/rad) */
	/* ADC calibration data for converting ADC values to servo angles */
	int16_t adc_zero[NUM_SERVO_CHANNELS];     /* ADC value at zero angle (radians) */
	float adc_scale[NUM_SERVO_CHANNELS];      /* ADC units per radian (can be negative) */
	/* IMU default configuration */
	uint8_t imu_accel_pwr_mode;  /* Accelerometer power mode (0=OFF, 2=LP, 3=LN) */
	uint8_t imu_accel_odr;        /* Accelerometer ODR (0x3-0xF, see ACCEL_CONFIG0_ACCEL_ODR_*) */
	uint8_t imu_accel_fs;         /* Accelerometer full scale (0x0-0x4, see ACCEL_CONFIG0_ACCEL_UI_FS_SEL_*) */
	uint8_t imu_accel_lpf;        /* Accelerometer low-pass filter (0-7, see ACCEL_CONFIG1_ACCEL_UI_FILT_BW_*) */
	uint8_t imu_gyro_pwr_mode;    /* Gyroscope power mode (0=OFF, 1=STANDBY, 2=LP, 3=LN) */
	uint8_t imu_gyro_odr;         /* Gyroscope ODR (0x3-0xF, see GYRO_CONFIG0_GYRO_ODR_*) */
	uint8_t imu_gyro_fs;          /* Gyroscope full scale (0-8, see GYRO_CONFIG0_GYRO_UI_FS_SEL_*) */
	uint8_t imu_gyro_lpf;         /* Gyroscope low-pass filter (0-7, see GYRO_CONFIG1_GYRO_UI_FILT_BW_*) */
	/* Gait configuration */
	uint8_t default_gait;  /* Default gait type (GAIT_TRIPOD, GAIT_WAVE, or GAIT_RIPPLE) */
};

/* Static instance */
static struct device_settings_t device_settings;

/* Separate mutexes for each data type */
static struct k_mutex servo_config_mutex;
static struct k_mutex adc_calibration_mutex;
static struct k_mutex storage_mutex;

static bool initialized = false;

/* Flash storage definitions */
#define STORAGE_MAGIC 0x53484152  /* "SHAR" */
#define STORAGE_VERSION 11  /* Version 11: Added default gait configuration */
#define STORAGE_OFFSET 0  /* Store at beginning of settings partition */

/* Storage header structure */
struct storage_header {
	uint32_t magic;
	uint32_t version;
	uint32_t crc32;  /* Simple checksum for data integrity */
};

/* Get settings partition ID from device tree - use node label "settings_partition" */
#define SETTINGS_PARTITION_ID FIXED_PARTITION_ID(settings_partition)

int device_settings_init_defaults(void) {
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	/* Initialize servo configuration defaults */
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.servo_center_pulse_us = 1500;  /* Center pulse width in microseconds (0 degrees) */
	device_settings.servo_range_deg = 270.0f;      /* Servo range in degrees (270 = ±135 degrees) */
	/* Calculate pulse range per radian: (2500 - 500) / (270 * PI/180) = 2000 / 4.712 ≈ 424.6 */
	float servo_range_rad = device_settings.servo_range_deg * 3.14159f / 180.0f;
	device_settings.servo_pulse_range_per_rad = 2000.0f / servo_range_rad;
	k_mutex_unlock(&servo_config_mutex);

	/* Initialize ADC calibration defaults */
	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	/* Default: assume ADC value 2048 (midpoint of 12-bit ADC) at zero angle */
	/* Default scale: assume ±2048 ADC units for ±2.356 radians (270 degree range) */
	/* This gives: scale = 2048 / 2.356 ≈ 868.8 ADC units per radian */
	for (uint8_t i = 0; i < NUM_SERVO_CHANNELS; i++) {
		device_settings.adc_zero[i] = 2048;  /* ADC value at zero angle */
		device_settings.adc_scale[i] = 2048.0f / 2.356f;  /* ADC units per radian */
	}
	k_mutex_unlock(&adc_calibration_mutex);

	/* Initialize IMU configuration defaults - optimized for robot motion tracking at ~100Hz
	 * Power mode: LN (Low Noise) for better accuracy
	 * ODR: 0x9 = 100 Hz for responsive motion tracking
	 * FS: 0x0 = 16G for accel, 2000dps for gyro (reasonable for robot motion)
	 * LPF: 4 = moderate filtering for noise reduction without excessive delay
	 */
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_accel_pwr_mode = 3;  /* LN mode (Low Noise) for better accuracy */
	device_settings.imu_accel_odr = 0x9;      /* 0x9 = 100 Hz */
	device_settings.imu_accel_fs = 0x0;        /* FS 0x0 = 16G */
	device_settings.imu_accel_lpf = 4;        /* LPF 4 = moderate filtering */
	device_settings.imu_gyro_pwr_mode = 3;    /* LN mode (Low Noise) for better accuracy */
	device_settings.imu_gyro_odr = 0x9;       /* 0x9 = 100 Hz */
	device_settings.imu_gyro_fs = 0x0;        /* FS 0x0 = 2000dps */
	device_settings.imu_gyro_lpf = 4;         /* LPF 4 = moderate filtering */
	device_settings.default_gait = GAIT_TRIPOD;  /* Default to tripod gait */
	k_mutex_unlock(&servo_config_mutex);

	LOG_INF("Shared data defaults initialized");

	/* Save defaults to flash */
	ret = device_settings_save();
	if (ret != 0) {
		LOG_WRN("Failed to save defaults to flash: %d", ret);
		/* Continue anyway - defaults are set in memory */
	} else {
		LOG_INF("Shared data defaults saved to flash");
	}

	return 0;
}

int device_settings_init(void) {
	int ret;
	
	if (initialized) {
		return 0;
	}

	/* Initialize mutexes */
	k_mutex_init(&servo_config_mutex);
	k_mutex_init(&adc_calibration_mutex);
	k_mutex_init(&storage_mutex);

	/* Initialize all data to zero (fallback if loading fails) */
	memset(&device_settings, 0, sizeof(device_settings));

	/* Mark as initialized before loading (load function checks this) */
	initialized = true;

	/* Try to load data from flash */
	ret = device_settings_load();
	if (ret == 0) {
		LOG_INF("Shared data module initialized and loaded from flash");
	} else {
		/* No valid data in flash, initialize defaults */
		LOG_INF("Shared data module initialized (no saved data found, using defaults)");
		ret = device_settings_init_defaults();
		if (ret != 0) {
			LOG_ERR("Failed to initialize defaults: %d", ret);
			return ret;
		}
	}

	return 0;
}

/* Servo configuration accessors */

int device_settings_get_servo_center_pulse(uint32_t *center_pulse_us) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (center_pulse_us == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*center_pulse_us = device_settings.servo_center_pulse_us;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int device_settings_set_servo_center_pulse(uint32_t center_pulse_us) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.servo_center_pulse_us = center_pulse_us;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int device_settings_get_servo_range(float *range_deg) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (range_deg == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*range_deg = device_settings.servo_range_deg;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int device_settings_set_servo_range(float range_deg) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	if (range_deg <= 0.0f || range_deg > 360.0f) {
		LOG_ERR("Invalid servo range: %.1f (must be 0-360 degrees)", range_deg);
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.servo_range_deg = range_deg;
	/* Recalculate pulse range per radian */
	float servo_range_rad = device_settings.servo_range_deg * 3.14159f / 180.0f;
	/* Use default pulse range of 2000us for full range */
	device_settings.servo_pulse_range_per_rad = 2000.0f / servo_range_rad;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int device_settings_get_servo_max_angle(float *max_angle_rad) {
	float range_deg;
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (max_angle_rad == NULL) {
		return -EINVAL;
	}

	ret = device_settings_get_servo_range(&range_deg);
	if (ret != 0) {
		return ret;
	}

	/* Calculate max angle from range: max = +range/2 */
	*max_angle_rad = (range_deg / 2.0f) * 3.14159f / 180.0f;

	return 0;
}

int device_settings_get_servo_min_angle(float *min_angle_rad) {
	float range_deg;
	int ret;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (min_angle_rad == NULL) {
		return -EINVAL;
	}

	ret = device_settings_get_servo_range(&range_deg);
	if (ret != 0) {
		return ret;
	}

	/* Calculate min angle from range: min = -range/2 */
	*min_angle_rad = -(range_deg / 2.0f) * 3.14159f / 180.0f;

	return 0;
}

int device_settings_get_servo_pulse_range_per_rad(float *pulse_range_per_rad) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (pulse_range_per_rad == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*pulse_range_per_rad = device_settings.servo_pulse_range_per_rad;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int device_settings_set_servo_pulse_range_per_rad(float pulse_range_per_rad) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.servo_pulse_range_per_rad = pulse_range_per_rad;
	k_mutex_unlock(&servo_config_mutex);

	return 0;
}

int device_settings_get_servo_min_pulse(uint32_t *min_pulse_us) {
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
	ret = device_settings_get_servo_center_pulse(&center_pulse);
	if (ret != 0) {
		return ret;
	}
	ret = device_settings_get_servo_range(&range_deg);
	if (ret != 0) {
		return ret;
	}
	ret = device_settings_get_servo_pulse_range_per_rad(&pulse_range_per_rad);
	if (ret != 0) {
		return ret;
	}

	/* Calculate: min_pulse = center - (range_rad * pulse_range_per_rad / 2) */
	float range_rad = range_deg * 3.14159f / 180.0f;
	float half_pulse_range = range_rad * pulse_range_per_rad / 2.0f;
	*min_pulse_us = (uint32_t)(center_pulse - half_pulse_range);

	return 0;
}

int device_settings_get_servo_max_pulse(uint32_t *max_pulse_us) {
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
	ret = device_settings_get_servo_center_pulse(&center_pulse);
	if (ret != 0) {
		return ret;
	}
	ret = device_settings_get_servo_range(&range_deg);
	if (ret != 0) {
		return ret;
	}
	ret = device_settings_get_servo_pulse_range_per_rad(&pulse_range_per_rad);
	if (ret != 0) {
		return ret;
	}

	/* Calculate: max_pulse = center + (range_rad * pulse_range_per_rad / 2) */
	float range_rad = range_deg * 3.14159f / 180.0f;
	float half_pulse_range = range_rad * pulse_range_per_rad / 2.0f;
	*max_pulse_us = (uint32_t)(center_pulse + half_pulse_range);

	return 0;
}

/* ADC calibration accessors */

int device_settings_get_adc_calibration(uint8_t channel, int16_t *adc_zero, float *adc_scale) {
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
	*adc_zero = device_settings.adc_zero[channel];
	*adc_scale = device_settings.adc_scale[channel];
	k_mutex_unlock(&adc_calibration_mutex);

	return 0;
}

int device_settings_set_adc_calibration(uint8_t channel, int16_t adc_zero, float adc_scale) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (channel >= NUM_SERVO_CHANNELS) {
		LOG_ERR("Invalid ADC channel: %d (max: %d)", channel, NUM_SERVO_CHANNELS - 1);
		return -EINVAL;
	}

	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	device_settings.adc_zero[channel] = adc_zero;
	device_settings.adc_scale[channel] = adc_scale;
	k_mutex_unlock(&adc_calibration_mutex);

	return 0;
}

int device_settings_get_all_adc_calibration(int16_t adc_zero[NUM_SERVO_CHANNELS], float adc_scale[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (adc_zero == NULL || adc_scale == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	memcpy(adc_zero, device_settings.adc_zero, sizeof(device_settings.adc_zero));
	memcpy(adc_scale, device_settings.adc_scale, sizeof(device_settings.adc_scale));
	k_mutex_unlock(&adc_calibration_mutex);

	return 0;
}

int device_settings_set_all_adc_calibration(const int16_t adc_zero[NUM_SERVO_CHANNELS], const float adc_scale[NUM_SERVO_CHANNELS]) {
	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}
	if (adc_zero == NULL || adc_scale == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);
	memcpy(device_settings.adc_zero, adc_zero, sizeof(device_settings.adc_zero));
	memcpy(device_settings.adc_scale, adc_scale, sizeof(device_settings.adc_scale));
	k_mutex_unlock(&adc_calibration_mutex);

	return 0;
}

/* IMU configuration accessors */

int device_settings_get_imu_accel_pwr_mode(uint8_t *pwr_mode) {
	if (!initialized || pwr_mode == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*pwr_mode = device_settings.imu_accel_pwr_mode;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_imu_accel_pwr_mode(uint8_t pwr_mode) {
	if (!initialized) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_accel_pwr_mode = pwr_mode;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_get_imu_accel_odr(uint8_t *odr) {
	if (!initialized || odr == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*odr = device_settings.imu_accel_odr;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_imu_accel_odr(uint8_t odr) {
	if (!initialized) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_accel_odr = odr;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_get_imu_accel_fs(uint8_t *fs) {
	if (!initialized || fs == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*fs = device_settings.imu_accel_fs;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_imu_accel_fs(uint8_t fs) {
	if (!initialized) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_accel_fs = fs;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_get_imu_gyro_pwr_mode(uint8_t *pwr_mode) {
	if (!initialized || pwr_mode == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*pwr_mode = device_settings.imu_gyro_pwr_mode;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_imu_gyro_pwr_mode(uint8_t pwr_mode) {
	if (!initialized) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_gyro_pwr_mode = pwr_mode;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_get_imu_gyro_odr(uint8_t *odr) {
	if (!initialized || odr == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*odr = device_settings.imu_gyro_odr;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_imu_gyro_odr(uint8_t odr) {
	if (!initialized) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_gyro_odr = odr;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_get_imu_gyro_fs(uint8_t *fs) {
	if (!initialized || fs == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*fs = device_settings.imu_gyro_fs;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_imu_gyro_fs(uint8_t fs) {
	if (!initialized) {
		return -EINVAL;
	}
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_gyro_fs = fs;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_get_imu_accel_lpf(uint8_t *lpf) {
	if (!initialized || lpf == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*lpf = device_settings.imu_accel_lpf;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_imu_accel_lpf(uint8_t lpf) {
	if (!initialized) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_accel_lpf = lpf;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_get_imu_gyro_lpf(uint8_t *lpf) {
	if (!initialized || lpf == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*lpf = device_settings.imu_gyro_lpf;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_imu_gyro_lpf(uint8_t lpf) {
	if (!initialized) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.imu_gyro_lpf = lpf;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

/* Gait configuration accessors */

int device_settings_get_default_gait(uint8_t *gait) {
	if (!initialized || gait == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	*gait = device_settings.default_gait;
	k_mutex_unlock(&servo_config_mutex);
	return 0;
}

int device_settings_set_default_gait(uint8_t gait) {
	if (!initialized) {
		return -EINVAL;
	}

	if (gait >= NUM_GAITS) {
		LOG_ERR("Invalid gait type: %d (max: %d)", gait, NUM_GAITS - 1);
		return -EINVAL;
	}

	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	device_settings.default_gait = gait;
	k_mutex_unlock(&servo_config_mutex);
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

int device_settings_save(void) {
	int ret;
	const struct flash_area *fa;
	const struct device *flash_dev;
	struct storage_header header;
	uint8_t write_buffer[sizeof(struct storage_header) + sizeof(struct device_settings_t)];
	size_t write_size;
	off_t offset;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&storage_mutex, K_FOREVER);

	/* Get flash area for settings partition */
	ret = flash_area_open(SETTINGS_PARTITION_ID, &fa);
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
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);

	/* Prepare header */
	header.magic = STORAGE_MAGIC;
	header.version = STORAGE_VERSION;
	
	/* Calculate CRC32 of the data */
	header.crc32 = calculate_crc32((const uint8_t *)&device_settings, sizeof(struct device_settings_t));

	/* Prepare write buffer: header + data */
	memcpy(write_buffer, &header, sizeof(struct storage_header));
	memcpy(write_buffer + sizeof(struct storage_header), &device_settings, sizeof(struct device_settings_t));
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
		k_mutex_unlock(&storage_mutex);
		return ret;
	}

	flash_area_close(fa);
	
	/* Unlock data mutexes */
	k_mutex_unlock(&adc_calibration_mutex);
	k_mutex_unlock(&servo_config_mutex);
	
	k_mutex_unlock(&storage_mutex);

	LOG_INF("Shared data saved to flash");
	return 0;
}

int device_settings_load(void) {
	int ret;
	const struct flash_area *fa;
	struct storage_header header;
	struct device_settings_t loaded_data;
	uint32_t calculated_crc;
	off_t offset;

	if (!initialized) {
		LOG_ERR("Shared data module not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&storage_mutex, K_FOREVER);

	/* Get flash area for settings partition */
	ret = flash_area_open(SETTINGS_PARTITION_ID, &fa);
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

	/* Check version - only accept current version */
	if (header.version != STORAGE_VERSION) {
		LOG_WRN("Version mismatch: stored=%d, expected=%d", header.version, STORAGE_VERSION);
		flash_area_close(fa);
		k_mutex_unlock(&storage_mutex);
		return -EINVAL;
	}

	/* Read data */
	ret = flash_area_read(fa, offset + sizeof(struct storage_header), 
	                      &loaded_data, sizeof(struct device_settings_t));
	if (ret != 0) {
		LOG_ERR("Failed to read data from flash: %d", ret);
		flash_area_close(fa);
		k_mutex_unlock(&storage_mutex);
		return ret;
	}
	
	/* Verify CRC32 */
	calculated_crc = calculate_crc32((const uint8_t *)&loaded_data, sizeof(struct device_settings_t));
	if (calculated_crc != header.crc32) {
		LOG_ERR("CRC32 mismatch: stored=0x%08X, calculated=0x%08X", header.crc32, calculated_crc);
		flash_area_close(fa);
		k_mutex_unlock(&storage_mutex);
		return -EINVAL;
	}

	/* Data is valid, copy to device_settings with all mutexes locked */
	k_mutex_lock(&servo_config_mutex, K_FOREVER);
	k_mutex_lock(&adc_calibration_mutex, K_FOREVER);

	memcpy(&device_settings, &loaded_data, sizeof(struct device_settings_t));

	k_mutex_unlock(&adc_calibration_mutex);
	k_mutex_unlock(&servo_config_mutex);

	flash_area_close(fa);
	k_mutex_unlock(&storage_mutex);

	LOG_INF("Shared data loaded from flash");
	return 0;
}

