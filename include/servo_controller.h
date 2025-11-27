#ifndef SERVO_CONTROLLER_H
#define SERVO_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @file servo_controller.h
 * @brief Servo controller thread module
 * 
 * This module provides a thread that controls servo motors.
 * The thread can be enabled and disabled dynamically.
 */

/**
 * @brief Initialize the servo controller thread module
 * 
 * Sets up the servo controller thread and registers it with the mode handler.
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

#endif /* SERVO_CONTROLLER_H */

