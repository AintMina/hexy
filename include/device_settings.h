#ifndef SHARED_DATA_H
#define SHARED_DATA_H

#include <stdint.h>
#include <stdbool.h>

#include "servo_controller.h"

/**
 * @file device_settings.h
 * @brief Shared data storage module for robot state
 * 
 * This module provides thread-safe access to shared robot data including
 * servo angles, leg positions, and robot delta position.
 * Multiple threads can read/write data through this interface.
 */

/* Number of legs */
#define NUM_LEGS 6

/* Number of dimensions (XYZ) */
#define NUM_DIMENSIONS 3

/**
 * @brief Initialize the shared data module
 * 
 * Initializes the shared data structure and mutexes.
 * Should be called early in main() before other modules use shared data.
 * 
 * @return 0 on success, negative error code on failure
 */
int device_settings_init(void);

/**
 * @brief Initialize default values for shared data
 * 
 * Sets default values for all shared data fields and saves them to flash.
 * This is called automatically by device_settings_init() if loading from flash fails,
 * but can also be called manually to reset to defaults.
 * 
 * @return 0 on success, negative error code on failure
 */
int device_settings_init_defaults(void);

/* Servo configuration accessors */

/**
 * @brief Get servo center pulse width
 * 
 * Thread-safe read of servo center pulse width in microseconds.
 * 
 * @param center_pulse_us Output pointer to store center pulse width
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_servo_center_pulse(uint32_t *center_pulse_us);

/**
 * @brief Set servo center pulse width
 * 
 * Thread-safe write of servo center pulse width in microseconds.
 * 
 * @param center_pulse_us Center pulse width in microseconds
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_servo_center_pulse(uint32_t center_pulse_us);

/**
 * @brief Get servo range
 * 
 * Thread-safe read of servo range in degrees (e.g., 180, 270, 360).
 * 
 * @param range_deg Output pointer to store range in degrees
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_servo_range(float *range_deg);

/**
 * @brief Set servo range
 * 
 * Thread-safe write of servo range in degrees (e.g., 180, 270, 360).
 * Min/max angles are calculated as ±range/2.
 * Also recalculates pulse range per radian and min/max pulse widths.
 * 
 * @param range_deg Servo range in degrees (0-360)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_servo_range(float range_deg);

/**
 * @brief Get servo maximum angle (calculated from range)
 * 
 * Thread-safe read of servo maximum angle in radians.
 * Calculated as +range/2.
 * 
 * @param max_angle_rad Output pointer to store maximum angle
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_servo_max_angle(float *max_angle_rad);

/**
 * @brief Get servo minimum angle (calculated from range)
 * 
 * Thread-safe read of servo minimum angle in radians.
 * Calculated as -range/2.
 * 
 * @param min_angle_rad Output pointer to store minimum angle
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_servo_min_angle(float *min_angle_rad);

/**
 * @brief Get servo pulse range per radian
 * 
 * Thread-safe read of servo pulse range per radian (us/rad).
 * 
 * @param pulse_range_per_rad Output pointer to store pulse range per radian
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_servo_pulse_range_per_rad(float *pulse_range_per_rad);

/**
 * @brief Set servo pulse range per radian
 * 
 * Thread-safe write of servo pulse range per radian (us/rad).
 * 
 * @param pulse_range_per_rad Pulse range per radian (us/rad)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_servo_pulse_range_per_rad(float pulse_range_per_rad);

/**
 * @brief Get calculated servo minimum pulse width
 * 
 * Calculates and returns the minimum pulse width based on center pulse,
 * minimum angle, and pulse range per radian.
 * 
 * @param min_pulse_us Output pointer to store minimum pulse width
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_servo_min_pulse(uint32_t *min_pulse_us);

/**
 * @brief Get calculated servo maximum pulse width
 * 
 * Calculates and returns the maximum pulse width based on center pulse,
 * maximum angle, and pulse range per radian.
 * 
 * @param max_pulse_us Output pointer to store maximum pulse width
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_servo_max_pulse(uint32_t *max_pulse_us);

/* ADC calibration accessors */

/**
 * @brief Get ADC calibration data for a channel
 * 
 * Thread-safe read of ADC calibration data (zero point and scale).
 * 
 * @param channel ADC channel (0-17)
 * @param adc_zero Output pointer to store ADC value at zero angle
 * @param adc_scale Output pointer to store ADC units per radian
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_adc_calibration(uint8_t channel, int16_t *adc_zero, float *adc_scale);

/**
 * @brief Set ADC calibration data for a channel
 * 
 * Thread-safe write of ADC calibration data (zero point and scale).
 * 
 * @param channel ADC channel (0-17)
 * @param adc_zero ADC value at zero angle (radians)
 * @param adc_scale ADC units per radian (can be negative)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_adc_calibration(uint8_t channel, int16_t adc_zero, float adc_scale);

/**
 * @brief Get all ADC calibration data
 * 
 * Thread-safe read of all ADC calibration data.
 * 
 * @param adc_zero Output array to store ADC zero values (must be NUM_SERVO_CHANNELS in size)
 * @param adc_scale Output array to store ADC scale values (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_all_adc_calibration(int16_t adc_zero[NUM_SERVO_CHANNELS], float adc_scale[NUM_SERVO_CHANNELS]);

/**
 * @brief Set all ADC calibration data
 * 
 * Thread-safe write of all ADC calibration data.
 * 
 * @param adc_zero Input array of ADC zero values (must be NUM_SERVO_CHANNELS in size)
 * @param adc_scale Input array of ADC scale values (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_all_adc_calibration(const int16_t adc_zero[NUM_SERVO_CHANNELS], const float adc_scale[NUM_SERVO_CHANNELS]);

/* IMU configuration accessors */

/**
 * @brief Get IMU accelerometer power mode
 * 
 * @param pwr_mode Output pointer to store power mode (0=OFF, 2=LP, 3=LN)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_imu_accel_pwr_mode(uint8_t *pwr_mode);

/**
 * @brief Set IMU accelerometer power mode
 * 
 * @param pwr_mode Power mode (0=OFF, 2=LP, 3=LN)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_imu_accel_pwr_mode(uint8_t pwr_mode);

/**
 * @brief Get IMU accelerometer ODR
 * 
 * @param odr Output pointer to store ODR value (0x3-0xF)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_imu_accel_odr(uint8_t *odr);

/**
 * @brief Set IMU accelerometer ODR
 * 
 * @param odr ODR value (0x3-0xF)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_imu_accel_odr(uint8_t odr);

/**
 * @brief Get IMU accelerometer full scale
 * 
 * @param fs Output pointer to store full scale (0x0-0x4)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_imu_accel_fs(uint8_t *fs);

/**
 * @brief Set IMU accelerometer full scale
 * 
 * @param fs Full scale (0x0-0x4)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_imu_accel_fs(uint8_t fs);

/**
 * @brief Get IMU gyroscope power mode
 * 
 * @param pwr_mode Output pointer to store power mode (0=OFF, 1=STANDBY, 2=LP, 3=LN)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_imu_gyro_pwr_mode(uint8_t *pwr_mode);

/**
 * @brief Set IMU gyroscope power mode
 * 
 * @param pwr_mode Power mode (0=OFF, 1=STANDBY, 2=LP, 3=LN)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_imu_gyro_pwr_mode(uint8_t pwr_mode);

/**
 * @brief Get IMU gyroscope ODR
 * 
 * @param odr Output pointer to store ODR value (0x3-0xF)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_imu_gyro_odr(uint8_t *odr);

/**
 * @brief Set IMU gyroscope ODR
 * 
 * @param odr ODR value (0x3-0xF)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_imu_gyro_odr(uint8_t odr);

/**
 * @brief Get IMU gyroscope full scale
 * 
 * @param fs Output pointer to store full scale (0-8)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_imu_gyro_fs(uint8_t *fs);

/**
 * @brief Set IMU gyroscope full scale
 * 
 * @param fs Full scale (0-8)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_imu_gyro_fs(uint8_t fs);

/**
 * @brief Get IMU accelerometer low-pass filter
 * 
 * @param lpf Output pointer to store LPF value (0-7)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_imu_accel_lpf(uint8_t *lpf);

/**
 * @brief Set IMU accelerometer low-pass filter
 * 
 * @param lpf LPF value (0-7, higher = more filtering)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_imu_accel_lpf(uint8_t lpf);

/**
 * @brief Get IMU gyroscope low-pass filter
 * 
 * @param lpf Output pointer to store LPF value (0-7)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_imu_gyro_lpf(uint8_t *lpf);

/**
 * @brief Set IMU gyroscope low-pass filter
 * 
 * @param lpf LPF value (0-7, higher = more filtering)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_imu_gyro_lpf(uint8_t lpf);

/* Gait configuration accessors */

/**
 * @brief Get default gait type
 * 
 * Thread-safe read of default gait type.
 * 
 * @param gait Output pointer to store gait type (GAIT_TRIPOD, GAIT_WAVE, or GAIT_RIPPLE)
 * @return 0 on success, negative error code on failure
 */
int device_settings_get_default_gait(uint8_t *gait);

/**
 * @brief Set default gait type
 * 
 * Thread-safe write of default gait type.
 * 
 * @param gait Gait type (GAIT_TRIPOD, GAIT_WAVE, or GAIT_RIPPLE)
 * @return 0 on success, negative error code on failure
 */
int device_settings_set_default_gait(uint8_t gait);

/* Storage functions */

/**
 * @brief Save shared data to flash storage
 * 
 * Saves the current shared data structure to the settings partition in flash.
 * The data is stored with a header containing magic number, version, and CRC32.
 * 
 * @return 0 on success, negative error code on failure
 */
int device_settings_save(void);

/**
 * @brief Load shared data from flash storage
 * 
 * Loads the shared data structure from the settings partition in flash.
 * Validates the data using magic number, version, and CRC32 checksum.
 * 
 * @return 0 on success, negative error code on failure
 */
int device_settings_load(void);

#endif /* SHARED_DATA_H */

