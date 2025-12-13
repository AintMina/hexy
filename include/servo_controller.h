#ifndef SERVO_CONTROLLER_H
#define SERVO_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/**
 * @file servo_controller.h
 * @brief Servo controller thread module
 * 
 * This module provides a thread that controls servo motors.
 * The thread can be enabled and disabled dynamically.
 */

/* Number of servo channels */
#define NUM_SERVO_CHANNELS 18

/**
 * @brief Initialize the servo controller thread module
 * 
 * Sets up the servo controller thread.
 * The thread will start when enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int servo_controller_init(void);

/**
 * @brief Enable the servo controller thread
 * 
 * Starts the servo controller thread. If the thread is already enabled,
 * this function has no effect.
 * 
 * @return 0 on success, negative error code on failure
 */
int servo_controller_enable(void);

/**
 * @brief Disable the servo controller thread
 * 
 * Stops the servo controller thread. The thread will continue to exist
 * but will not perform any work until re-enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int servo_controller_disable(void);

/**
 * @brief Check if the servo controller thread is enabled
 * 
 * @return true if enabled, false otherwise
 */
bool servo_controller_is_enabled(void);

/**
 * @brief Convert angle in radians to servo pulse width in microseconds
 * 
 * Converts an angle in radians to the corresponding servo pulse width.
 * 0 radians corresponds to the middle position (1500us).
 * The servo range is ±135 degrees (±2.356 radians) corresponding to
 * 500us to 2500us pulse width.
 * 
 * @param angle_rad Angle in radians (-2.356 to +2.356 for full range)
 * @return Pulse width in microseconds (clamped to 500-2500us)
 */
uint32_t servo_angle_to_pulse_us(float angle_rad);

/**
 * @brief Set servo angle in radians
 * 
 * Sets the specified servo channel to the given angle in radians.
 * 0 radians corresponds to the middle position.
 * 
 * @param channel Servo channel (0-17)
 * @param angle_rad Angle in radians
 * @return 0 on success, negative error code on failure
 */
int servo_set_angle(uint8_t channel, float angle_rad);

/**
 * @brief Set all servo angles in radians (fast, direct update)
 * 
 * Updates all 18 servo angles in the shared data structure.
 * The servo controller thread will apply these angles on its next cycle.
 * This is faster than individual servo_set_angle() calls.
 * 
 * @param angles Array of 18 angles in radians
 * @return 0 on success, negative error code on failure
 */
int servo_set_all_angles(const float angles[NUM_SERVO_CHANNELS]);

/**
 * @brief Set leg servo angles (3 servos per leg)
 * 
 * Updates 3 servos for a specific leg (0-5).
 * Each leg has 3 servos: leg 0 = servos 0-2, leg 1 = servos 3-5, etc.
 * 
 * @param leg_num Leg number (0-5)
 * @param angles Array of 3 angles in radians
 * @return 0 on success, negative error code on failure
 */
int servo_set_leg_angles(uint8_t leg_num, const float angles[3]);

/**
 * @brief Refresh cached servo configuration from shared_data
 * 
 * Fetches the current servo configuration values from shared_data and
 * updates the local cache. This should be called after modifying
 * servo configuration values in shared_data.
 * 
 * @return 0 on success, negative error code on failure
 */
int servo_controller_refresh_config(void);

/**
 * @brief Get all servo angles (for logging purposes)
 * 
 * Thread-safe read of all servo angles from servo_controller storage.
 * 
 * @param angles Output array to store angles (must be NUM_SERVO_CHANNELS in size)
 * @return 0 on success, negative error code on failure
 */
int servo_get_all_angles(float angles[NUM_SERVO_CHANNELS]);

#endif /* SERVO_CONTROLLER_H */

