#ifndef SHARED_DATA_H
#define SHARED_DATA_H

#include <stdint.h>
#include <stdbool.h>

#include "servo_controller.h"

/**
 * @file shared_data.h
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
int shared_data_init(void);

/**
 * @brief Initialize default values for shared data
 * 
 * Sets default values for all shared data fields and saves them to flash.
 * This is called automatically by shared_data_init() if loading from flash fails,
 * but can also be called manually to reset to defaults.
 * 
 * @return 0 on success, negative error code on failure
 */
int shared_data_init_defaults(void);

/* Servo angles accessors */

/**
 * @brief Get all servo angles
 * 
 * Thread-safe read of all servo angles.
 * 
 * @param angles Output array to store angles (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_angles(float angles[NUM_SERVO_CHANNELS]);

/**
 * @brief Set all servo angles
 * 
 * Thread-safe write of all servo angles.
 * 
 * @param angles Input array of angles (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_servo_angles(const float angles[NUM_SERVO_CHANNELS]);

/**
 * @brief Get leg servo angles (3 servos per leg)
 * 
 * Thread-safe read of 3 servo angles for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param angles Output array to store 3 angles
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_leg_angles(uint8_t leg_num, float angles[3]);

/**
 * @brief Set leg servo angles (3 servos per leg)
 * 
 * Thread-safe write of 3 servo angles for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param angles Input array of 3 angles
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_leg_angles(uint8_t leg_num, const float angles[3]);

/**
 * @brief Get a single servo angle
 * 
 * Thread-safe read of a single servo angle.
 * 
 * @param channel Servo channel (0-17)
 * @param angle_rad Output pointer to store angle
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_angle(uint8_t channel, float *angle_rad);

/**
 * @brief Set a single servo angle
 * 
 * Thread-safe write of a single servo angle.
 * 
 * @param channel Servo channel (0-17)
 * @param angle_rad Angle in radians
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_servo_angle(uint8_t channel, float angle_rad);

/* Servo offsets accessors */

/**
 * @brief Get a single servo offset
 * 
 * Thread-safe read of a single servo offset.
 * 
 * @param channel Servo channel (0-17)
 * @param offset_rad Output pointer to store offset in radians
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_offset(uint8_t channel, float *offset_rad);

/**
 * @brief Set a single servo offset
 * 
 * Thread-safe write of a single servo offset.
 * 
 * @param channel Servo channel (0-17)
 * @param offset_rad Offset in radians
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_servo_offset(uint8_t channel, float offset_rad);

/**
 * @brief Get all servo offsets
 * 
 * Thread-safe read of all servo offsets.
 * 
 * @param offsets Output array to store offsets (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_all_servo_offsets(float offsets[NUM_SERVO_CHANNELS]);

/**
 * @brief Set all servo offsets
 * 
 * Thread-safe write of all servo offsets.
 * 
 * @param offsets Input array of offsets (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_all_servo_offsets(const float offsets[NUM_SERVO_CHANNELS]);

/**
 * @brief Get leg servo offsets (3 servos per leg)
 * 
 * Thread-safe read of 3 servo offsets for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param offsets Output array to store 3 offsets
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_leg_servo_offsets(uint8_t leg_num, float offsets[3]);

/**
 * @brief Set leg servo offsets (3 servos per leg)
 * 
 * Thread-safe write of 3 servo offsets for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param offsets Input array of 3 offsets
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_leg_servo_offsets(uint8_t leg_num, const float offsets[3]);

/**
 * @brief Get effective servo angle (angle + offset)
 * 
 * Thread-safe read of effective servo angle (base angle + offset).
 * This is useful when applying offsets to servo commands.
 * 
 * @param channel Servo channel (0-17)
 * @param effective_angle_rad Output pointer to store effective angle in radians
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_effective_servo_angle(uint8_t channel, float *effective_angle_rad);

/* Servo configuration accessors */

/**
 * @brief Get servo center pulse width
 * 
 * Thread-safe read of servo center pulse width in microseconds.
 * 
 * @param center_pulse_us Output pointer to store center pulse width
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_center_pulse(uint32_t *center_pulse_us);

/**
 * @brief Set servo center pulse width
 * 
 * Thread-safe write of servo center pulse width in microseconds.
 * 
 * @param center_pulse_us Center pulse width in microseconds
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_servo_center_pulse(uint32_t center_pulse_us);

/**
 * @brief Get servo range
 * 
 * Thread-safe read of servo range in degrees (e.g., 180, 270, 360).
 * 
 * @param range_deg Output pointer to store range in degrees
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_range(float *range_deg);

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
int shared_data_set_servo_range(float range_deg);

/**
 * @brief Get servo maximum angle (calculated from range)
 * 
 * Thread-safe read of servo maximum angle in radians.
 * Calculated as +range/2.
 * 
 * @param max_angle_rad Output pointer to store maximum angle
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_max_angle(float *max_angle_rad);

/**
 * @brief Get servo minimum angle (calculated from range)
 * 
 * Thread-safe read of servo minimum angle in radians.
 * Calculated as -range/2.
 * 
 * @param min_angle_rad Output pointer to store minimum angle
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_min_angle(float *min_angle_rad);

/**
 * @brief Get servo pulse range per radian
 * 
 * Thread-safe read of servo pulse range per radian (us/rad).
 * 
 * @param pulse_range_per_rad Output pointer to store pulse range per radian
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_pulse_range_per_rad(float *pulse_range_per_rad);

/**
 * @brief Set servo pulse range per radian
 * 
 * Thread-safe write of servo pulse range per radian (us/rad).
 * 
 * @param pulse_range_per_rad Pulse range per radian (us/rad)
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_servo_pulse_range_per_rad(float pulse_range_per_rad);

/**
 * @brief Get calculated servo minimum pulse width
 * 
 * Calculates and returns the minimum pulse width based on center pulse,
 * minimum angle, and pulse range per radian.
 * 
 * @param min_pulse_us Output pointer to store minimum pulse width
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_min_pulse(uint32_t *min_pulse_us);

/**
 * @brief Get calculated servo maximum pulse width
 * 
 * Calculates and returns the maximum pulse width based on center pulse,
 * maximum angle, and pulse range per radian.
 * 
 * @param max_pulse_us Output pointer to store maximum pulse width
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_servo_max_pulse(uint32_t *max_pulse_us);

/* Leg positions accessors */

/**
 * @brief Get leg position (XYZ)
 * 
 * Thread-safe read of XYZ position for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param position Output array to store 3 floats (XYZ)
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_leg_position(uint8_t leg_num, float position[3]);

/**
 * @brief Set leg position (XYZ)
 * 
 * Thread-safe write of XYZ position for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param position Input array of 3 floats (XYZ)
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_leg_position(uint8_t leg_num, const float position[3]);

/**
 * @brief Get all leg positions
 * 
 * Thread-safe read of all leg positions.
 * 
 * @param positions Output array to store positions (must be NUM_LEGS x 3 in size)
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_all_leg_positions(float positions[NUM_LEGS][3]);

/**
 * @brief Set all leg positions
 * 
 * Thread-safe write of all leg positions.
 * 
 * @param positions Input array of positions (must be NUM_LEGS x 3 in size)
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_all_leg_positions(const float positions[NUM_LEGS][3]);

/* Robot delta position accessors */

/**
 * @brief Get robot delta position
 * 
 * Thread-safe read of robot delta position (XYZ).
 * 
 * @param delta_position Output array to store 3 floats (XYZ)
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_robot_delta_position(float delta_position[3]);

/**
 * @brief Set robot delta position
 * 
 * Thread-safe write of robot delta position (XYZ).
 * 
 * @param delta_position Input array of 3 floats (XYZ)
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_robot_delta_position(const float delta_position[3]);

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
int shared_data_get_adc_calibration(uint8_t channel, int16_t *adc_zero, float *adc_scale);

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
int shared_data_set_adc_calibration(uint8_t channel, int16_t adc_zero, float adc_scale);

/**
 * @brief Get all ADC calibration data
 * 
 * Thread-safe read of all ADC calibration data.
 * 
 * @param adc_zero Output array to store ADC zero values (must be NUM_SERVO_CHANNELS in size)
 * @param adc_scale Output array to store ADC scale values (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int shared_data_get_all_adc_calibration(int16_t adc_zero[NUM_SERVO_CHANNELS], float adc_scale[NUM_SERVO_CHANNELS]);

/**
 * @brief Set all ADC calibration data
 * 
 * Thread-safe write of all ADC calibration data.
 * 
 * @param adc_zero Input array of ADC zero values (must be NUM_SERVO_CHANNELS in size)
 * @param adc_scale Input array of ADC scale values (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int shared_data_set_all_adc_calibration(const int16_t adc_zero[NUM_SERVO_CHANNELS], const float adc_scale[NUM_SERVO_CHANNELS]);

/* Storage functions */

/**
 * @brief Save shared data to flash storage
 * 
 * Saves the current shared data structure to the data partition in flash.
 * The data is stored with a header containing magic number, version, and CRC32.
 * 
 * @return 0 on success, negative error code on failure
 */
int shared_data_save(void);

/**
 * @brief Load shared data from flash storage
 * 
 * Loads the shared data structure from the data partition in flash.
 * Validates the data using magic number, version, and CRC32 checksum.
 * 
 * @return 0 on success, negative error code on failure
 */
int shared_data_load(void);

#endif /* SHARED_DATA_H */

