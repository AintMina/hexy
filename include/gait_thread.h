#ifndef GAIT_THREAD_H
#define GAIT_THREAD_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @file gait_thread.h
 * @brief Gait thread module for periodic gait calculation
 * 
 * This module provides a thread that periodically calculates leg positions
 * based on gait patterns, velocity, and acceleration. The thread runs at
 * a configurable interval (gait_timestep) when enabled.
 */

/**
 * @brief Initialize the gait thread module
 * 
 * Initializes mutexes and thread state.
 * The thread will start when enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int gait_thread_init(void);

/**
 * @brief Enable the gait thread
 * 
 * Starts the gait thread. If the thread is already enabled,
 * this function has no effect.
 * 
 * @return 0 on success, negative error code on failure
 */
int gait_thread_enable(void);

/**
 * @brief Disable the gait thread
 * 
 * Stops the gait thread. The thread will continue to exist
 * but will not perform any work until re-enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int gait_thread_disable(void);

/**
 * @brief Check if the gait thread is enabled
 * 
 * @return true if enabled, false otherwise
 */
bool gait_thread_is_enabled(void);

#endif /* GAIT_THREAD_H */

