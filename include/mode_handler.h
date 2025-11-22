#ifndef MODE_HANDLER_H
#define MODE_HANDLER_H

#include "command_message.h"
#include <stdint.h>
#include <zephyr/kernel.h>

/**
 * @brief Initialize the mode handler
 * 
 * Sets up mutex, initializes mode to IDLE, and registers ZBUS listener.
 * 
 * @return 0 on success, negative error code on failure
 */
int mode_init(void);

/**
 * @brief Deinitialize the mode handler
 * 
 * Cleans up resources and stops threads.
 * 
 * @return 0 on success, negative error code on failure
 */
int mode_deinit(void);

/**
 * @brief Get the current operating mode
 * 
 * Thread-safe function to query the current mode.
 * 
 * @return Current mode enum value
 */
enum mode_e get_mode(void);

/**
 * @brief Register a thread ID with the mode handler
 * 
 * Threads should call this function after creation to register
 * themselves with the mode handler for lifecycle management.
 * 
 * @param thread_type Type identifier for the thread (e.g., "robot_controller", "calibration", "sensor")
 * @param thread_id The thread ID (k_tid_t) to register
 * @return 0 on success, negative error code on failure
 */
int mode_register_thread(const char *thread_type, k_tid_t thread_id);

#endif /* MODE_HANDLER_H */

