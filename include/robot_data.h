#ifndef ROBOT_DATA_H
#define ROBOT_DATA_H

#include <stdint.h>
#include <stdbool.h>

#include "servo_controller.h"
#include "adc_thread.h"
#include "gait.h"

/**
 * @file robot_data.h
 * @brief Robot state data module for runtime robot state
 * 
 * This module provides thread-safe access to robot runtime state data including
 * servo angles, servo offsets, leg positions, and robot delta position.
 * This data is NOT stored in NVM - it's runtime state only.
 * Multiple threads can read/write data through this interface.
 */

/* Number of legs */
#define NUM_LEGS 6

/* Number of dimensions (XYZ) */
#define NUM_DIMENSIONS 3

/* Robot log data structure - for logging ADC timestamp, ADC values, and servo angles */
struct robot_log_data_t {
	uint32_t timestamp_ms;  /* ADC timestamp in milliseconds */
	float adc_values[NUM_ADC_CHANNELS];  /* ADC values in radians (18 channels) */
	float servo_angles[NUM_SERVO_CHANNELS];  /* Servo angles in radians (18 channels) */
};

/* IMU data structure - for storing accelerometer and gyroscope readings */
struct imu_data_t {
	uint32_t timestamp_ms;  /* IMU reading timestamp in milliseconds */
	int16_t accel[3];       /* Accelerometer data (X, Y, Z) in raw sensor units */
	int16_t gyro[3];        /* Gyroscope data (X, Y, Z) in raw sensor units */
};

/**
 * @brief Initialize the robot data module
 * 
 * Initializes the robot data structure and mutexes.
 * Should be called early in main() before other modules use robot data.
 * 
 * @return 0 on success, negative error code on failure
 */
int robot_data_init(void);

/* Servo angles accessors */

/**
 * @brief Get all servo angles
 * 
 * Thread-safe read of all servo angles.
 * 
 * @param angles Output array to store angles (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_all_servo_angles(float angles[NUM_SERVO_CHANNELS]);

/**
 * @brief Set all servo angles
 * 
 * Thread-safe write of all servo angles.
 * 
 * @param angles Input array of angles (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_all_servo_angles(const float angles[NUM_SERVO_CHANNELS]);

/**
 * @brief Set leg servo angles (3 servos per leg)
 * 
 * Thread-safe write of 3 servo angles for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param angles Input array of 3 angles
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_leg_servo_angles(uint8_t leg_num, const float angles[3]);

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
int robot_data_get_servo_offset(uint8_t channel, float *offset_rad);

/**
 * @brief Set a single servo offset
 * 
 * Thread-safe write of a single servo offset.
 * 
 * @param channel Servo channel (0-17)
 * @param offset_rad Offset in radians
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_servo_offset(uint8_t channel, float offset_rad);

/**
 * @brief Get all servo offsets
 * 
 * Thread-safe read of all servo offsets.
 * 
 * @param offsets Output array to store offsets (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_all_servo_offsets(float offsets[NUM_SERVO_CHANNELS]);

/**
 * @brief Set all servo offsets
 * 
 * Thread-safe write of all servo offsets.
 * 
 * @param offsets Input array of offsets (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_all_servo_offsets(const float offsets[NUM_SERVO_CHANNELS]);

/**
 * @brief Get leg servo offsets (3 servos per leg)
 * 
 * Thread-safe read of 3 servo offsets for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param offsets Output array to store 3 offsets
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_leg_servo_offsets(uint8_t leg_num, float offsets[3]);

/**
 * @brief Set leg servo offsets (3 servos per leg)
 * 
 * Thread-safe write of 3 servo offsets for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param offsets Input array of 3 offsets
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_leg_servo_offsets(uint8_t leg_num, const float offsets[3]);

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
int robot_data_get_effective_servo_angle(uint8_t channel, float *effective_angle_rad);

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
int robot_data_get_leg_position(uint8_t leg_num, float position[3]);

/**
 * @brief Set leg position (XYZ)
 * 
 * Thread-safe write of XYZ position for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param position Input array of 3 floats (XYZ)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_leg_position(uint8_t leg_num, const float position[3]);

/**
 * @brief Get all leg positions
 * 
 * Thread-safe read of all leg positions.
 * 
 * @param positions Output array to store positions (must be NUM_LEGS x 3 in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_all_leg_positions(float positions[NUM_LEGS][3]);

/**
 * @brief Set all leg positions
 * 
 * Thread-safe write of all leg positions.
 * 
 * @param positions Input array of positions (must be NUM_LEGS x 3 in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_all_leg_positions(const float positions[NUM_LEGS][3]);

/* Robot delta position accessors */

/**
 * @brief Get robot delta position
 * 
 * Thread-safe read of robot delta position (XYZ).
 * 
 * @param delta_position Output array to store 3 floats (XYZ)
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_robot_delta_position(float delta_position[3]);

/**
 * @brief Get robot delta position (full: acceleration + rotation)
 * 
 * Thread-safe read of robot delta position with acceleration and rotation.
 * Array format: [accel_x, accel_y, accel_z, rot_x, rot_y, rot_z]
 * 
 * @param delta_position Output array to store 6 floats (3 acceleration + 3 rotation)
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_robot_delta_position_full(float delta_position[6]);

/**
 * @brief Set robot delta position
 * 
 * Thread-safe write of robot delta position (XYZ).
 * 
 * @param delta_position Input array of 3 floats (XYZ)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_robot_delta_position(const float delta_position[3]);

/**
 * @brief Set robot delta position (full: acceleration + rotation)
 * 
 * Thread-safe write of robot delta position with acceleration and rotation.
 * Array format: [accel_x, accel_y, accel_z, rot_x, rot_y, rot_z]
 * 
 * @param delta_position Input array of 6 floats (3 acceleration + 3 rotation)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_robot_delta_position_full(const float delta_position[6]);

/* ADC log data accessors */

/**
 * @brief Set ADC log timestamp and ADC values
 * 
 * Thread-safe write of ADC timestamp and ADC values (in radians) to the log structure.
 * 
 * @param timestamp_ms ADC timestamp in milliseconds
 * @param adc_values Array of ADC values in radians (must be NUM_ADC_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_adc_log_timestamp_and_values(uint32_t timestamp_ms, const float adc_values[NUM_ADC_CHANNELS]);

/**
 * @brief Set ADC log servo angles
 * 
 * Thread-safe write of servo angles to the log structure.
 * 
 * @param servo_angles Array of servo angles in radians (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_adc_log_servo_angles(const float servo_angles[NUM_SERVO_CHANNELS]);

/**
 * @brief Get robot log data
 * 
 * Thread-safe read of the complete robot log data structure.
 * 
 * @param log_data Output pointer to store log data
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_adc_log_data(struct robot_log_data_t *log_data);

/* IMU data accessors */

/**
 * @brief Set IMU accelerometer data
 * 
 * Thread-safe write of accelerometer data to the IMU data structure.
 * 
 * @param timestamp_ms IMU reading timestamp in milliseconds
 * @param accel Array of 3 accelerometer values (X, Y, Z) in raw sensor units
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_imu_accel(uint32_t timestamp_ms, const int16_t accel[3]);

/**
 * @brief Set IMU gyroscope data
 * 
 * Thread-safe write of gyroscope data to the IMU data structure.
 * 
 * @param timestamp_ms IMU reading timestamp in milliseconds
 * @param gyro Array of 3 gyroscope values (X, Y, Z) in raw sensor units
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_imu_gyro(uint32_t timestamp_ms, const int16_t gyro[3]);

/**
 * @brief Get IMU data
 * 
 * Thread-safe read of the complete IMU data structure.
 * 
 * @param imu_data_out Output pointer to store IMU data
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_imu_data(struct imu_data_t *imu_data_out);

/* Gait-related data accessors */

/**
 * @brief Get velocity
 * 
 * Thread-safe read of current velocity (X, Y).
 * 
 * @param velocity Output pointer to store velocity
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_velocity(struct velocity_t *velocity);

/**
 * @brief Set velocity
 * 
 * Thread-safe write of velocity (X, Y).
 * 
 * @param velocity Input pointer to velocity structure
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_velocity(const struct velocity_t *velocity);

/**
 * @brief Get acceleration
 * 
 * Thread-safe read of current acceleration (X, Y).
 * 
 * @param acceleration Output array to store 2 floats (X, Y)
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_acceleration(float acceleration[2]);

/**
 * @brief Set acceleration
 * 
 * Thread-safe write of acceleration (X, Y).
 * 
 * @param acceleration Input array of 2 floats (X, Y)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_acceleration(const float acceleration[2]);

/**
 * @brief Add to acceleration
 * 
 * Thread-safe addition to acceleration (X, Y). Used by MOVE commands
 * to accumulate acceleration values.
 * 
 * @param acceleration Input array of 2 floats (X, Y) to add
 * @return 0 on success, negative error code on failure
 */
int robot_data_add_acceleration(const float acceleration[2]);

/**
 * @brief Get gait timestep
 * 
 * Thread-safe read of gait update period in milliseconds.
 * 
 * @param timestep_ms Output pointer to store timestep in milliseconds
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_gait_timestep(uint32_t *timestep_ms);

/**
 * @brief Set gait timestep
 * 
 * Thread-safe write of gait update period in milliseconds.
 * 
 * @param timestep_ms Timestep in milliseconds
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_gait_timestep(uint32_t timestep_ms);

/**
 * @brief Get gait selection
 * 
 * Thread-safe read of currently selected gait type.
 * 
 * @param gait Output pointer to store gait type
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_gait_selection(enum gait_type_e *gait);

/**
 * @brief Set gait selection
 * 
 * Thread-safe write of gait type.
 * 
 * @param gait Gait type (GAIT_TRIPOD, GAIT_WAVE, or GAIT_RIPPLE)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_gait_selection(enum gait_type_e gait);

/**
 * @brief Get gait time
 * 
 * Thread-safe read of current time in gait cycle (0.0 to 1.0).
 * 
 * @param time Output pointer to store gait time
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_gait_time(float *time);

/**
 * @brief Set gait time
 * 
 * Thread-safe write of gait cycle time (0.0 to 1.0).
 * 
 * @param time Gait cycle time (0.0 to 1.0)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_gait_time(float time);

/**
 * @brief Get friction
 * 
 * Thread-safe read of friction coefficient (0.0 to 1.0).
 * 
 * @param friction Output pointer to store friction coefficient
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_friction(float *friction);

/**
 * @brief Set friction
 * 
 * Thread-safe write of friction coefficient (>= 0.0).
 * Friction represents damping: velocity is multiplied by (1 - friction * dt) each cycle.
 * Higher values provide stronger damping. Typical range: 0.5 to 5.0.
 * 
 * @param friction Friction coefficient (>= 0.0)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_friction(float friction);

/**
 * @brief Get max velocity
 * 
 * Thread-safe read of maximum velocity magnitude.
 * 
 * @param max_velocity Output pointer to store max velocity
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_max_velocity(float *max_velocity);

/**
 * @brief Set max velocity
 * 
 * Thread-safe write of maximum velocity magnitude.
 * 
 * @param max_velocity Maximum velocity magnitude (>= 0.0)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_max_velocity(float max_velocity);

/**
 * @brief Get gait offset for a leg
 * 
 * Thread-safe read of gait home/rest position for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param offset Output array to store 3 floats (X, Y, Z)
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_gait_offset(uint8_t leg_num, float offset[3]);

/**
 * @brief Set gait offset for a leg
 * 
 * Thread-safe write of gait home/rest position for a specific leg.
 * 
 * @param leg_num Leg number (0-5)
 * @param offset Input array of 3 floats (X, Y, Z)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_gait_offset(uint8_t leg_num, const float offset[3]);

/**
 * @brief Get all gait offsets
 * 
 * Thread-safe read of all gait home/rest positions.
 * 
 * @param offsets Output array to store offsets (must be NUM_LEGS x 3 in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_get_all_gait_offsets(float offsets[NUM_LEGS][3]);

/**
 * @brief Set all gait offsets
 * 
 * Thread-safe write of all gait home/rest positions.
 * 
 * @param offsets Input array of offsets (must be NUM_LEGS x 3 in size)
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_all_gait_offsets(const float offsets[NUM_LEGS][3]);

/**
 * @brief Get walk height
 * 
 * Thread-safe read of walk height (how low the Bezier curve base is).
 * 
 * @return Walk height in mm (>= 0.0) - base Z offset
 */
float robot_data_get_walk_height(void);

/**
 * @brief Set walk height
 * 
 * Thread-safe write of walk height (how low the Bezier curve base is).
 * 
 * @param walk_height Walk height in mm (>= 0.0) - base Z offset
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_walk_height(float walk_height);

/**
 * @brief Get step height
 * 
 * Thread-safe read of step height (how high legs lift during swing phase).
 * 
 * @return Step height in mm (>= 0.0)
 */
float robot_data_get_step_height(void);

/**
 * @brief Set step height
 * 
 * Thread-safe write of step height (how high legs lift during swing phase).
 * 
 * @param step_height Step height in mm (>= 0.0) - Bezier arc height
 * @return 0 on success, negative error code on failure
 */
int robot_data_set_step_height(float step_height);

#endif /* ROBOT_DATA_H */

