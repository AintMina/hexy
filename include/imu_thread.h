#ifndef IMU_THREAD_H
#define IMU_THREAD_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @file imu_thread.h
 * @brief IMU reading thread module
 * 
 * This module provides a thread that periodically reads IMU data (accelerometer and gyroscope).
 * The thread can be enabled and disabled dynamically for each sensor.
 */

/**
 * @brief Initialize the IMU thread module
 * 
 * Sets up the IMU thread and initializes the sensor device.
 * The thread will start reading when sensors are enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int imu_thread_init(void);

/**
 * @brief Enable accelerometer readings
 * 
 * Starts periodic accelerometer readings. If already enabled,
 * this function has no effect.
 * 
 * @return 0 on success, negative error code on failure
 */
int imu_thread_enable_accel(void);

/**
 * @brief Disable accelerometer readings
 * 
 * Stops periodic accelerometer readings.
 * 
 * @return 0 on success, negative error code on failure
 */
int imu_thread_disable_accel(void);

/**
 * @brief Check if accelerometer is enabled
 * 
 * @return true if enabled, false otherwise
 */
bool imu_thread_is_accel_enabled(void);

/**
 * @brief Enable gyroscope readings
 * 
 * Starts periodic gyroscope readings. If already enabled,
 * this function has no effect.
 * 
 * @return 0 on success, negative error code on failure
 */
int imu_thread_enable_gyro(void);

/**
 * @brief Disable gyroscope readings
 * 
 * Stops periodic gyroscope readings.
 * 
 * @return 0 on success, negative error code on failure
 */
int imu_thread_disable_gyro(void);

/**
 * @brief Check if gyroscope is enabled
 * 
 * @return true if enabled, false otherwise
 */
bool imu_thread_is_gyro_enabled(void);

/**
 * @brief Set the IMU USB logging state
 * 
 * Enables or disables sending IMU data over USB. When enabled, IMU readings
 * are published to the USB output channel automatically.
 * 
 * @param enable true to enable USB logging, false to disable
 * @return 0 on success, negative error code on failure
 */
int imu_thread_set_usb_log(bool enable);

/**
 * @brief Get the IMU USB logging state
 * 
 * @return true if USB logging is enabled, false otherwise
 */
bool imu_thread_get_usb_log(void);

/**
 * @brief Reconfigure IMU with current settings from device_settings
 * 
 * This function reconfigures the IMU using the current settings stored
 * in device_settings. Useful after changing IMU configuration.
 * 
 * @return 0 on success, negative error code on failure
 */
int imu_thread_reconfigure(void);

#endif /* IMU_THREAD_H */

