#ifndef KINEMATICS_THREAD_H
#define KINEMATICS_THREAD_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @file kinematics_thread.h
 * @brief Kinematics thread module for calculating servo angles from leg positions
 * 
 * This module provides a thread that listens for kinematics update notifications,
 * calculates servo angles from leg positions using inverse kinematics, and
 * publishes servo update notifications to the servo controller.
 */

/**
 * @brief Initialize the kinematics thread module
 * 
 * Initializes mutexes, semaphores, and registers zbus listeners.
 * The thread will start when enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int kinematics_thread_init(void);

/**
 * @brief Enable the kinematics thread
 * 
 * Starts the kinematics thread. If the thread is already enabled,
 * this function has no effect.
 * 
 * @return 0 on success, negative error code on failure
 */
int kinematics_thread_enable(void);

/**
 * @brief Disable the kinematics thread
 * 
 * Stops the kinematics thread. The thread will continue to exist
 * but will not perform any work until re-enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int kinematics_thread_disable(void);

/**
 * @brief Check if the kinematics thread is enabled
 * 
 * @return true if enabled, false otherwise
 */
bool kinematics_thread_is_enabled(void);

#endif /* KINEMATICS_THREAD_H */

