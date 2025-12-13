#ifndef ADC_THREAD_H
#define ADC_THREAD_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @file adc_thread.h
 * @brief ADC reading thread module
 * 
 * This module provides a thread that periodically reads ADC channels.
 * The thread can be enabled and disabled dynamically.
 */

/* Number of ADC channels */
#define NUM_ADC_CHANNELS 18

/**
 * @brief Initialize the ADC thread module
 * 
 * Sets up the ADC thread.
 * The thread will start reading when enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int adc_thread_init(void);

/**
 * @brief Enable the ADC thread
 * 
 * Starts periodic ADC readings. If the thread is already enabled,
 * this function has no effect.
 * 
 * @return 0 on success, negative error code on failure
 */
int adc_thread_enable(void);

/**
 * @brief Disable the ADC thread
 * 
 * Stops periodic ADC readings. The thread will continue to exist
 * but will not perform readings until re-enabled.
 * 
 * @return 0 on success, negative error code on failure
 */
int adc_thread_disable(void);

/**
 * @brief Check if the ADC thread is enabled
 * 
 * @return true if enabled, false otherwise
 */
bool adc_thread_is_enabled(void);

/**
 * @brief Set the ADC reading interval
 * 
 * Sets the time interval between ADC readings in milliseconds.
 * 
 * @param interval_ms Reading interval in milliseconds (minimum 1ms)
 * @return 0 on success, negative error code on failure
 */
int adc_thread_set_interval(uint32_t interval_ms);

/**
 * @brief Get the ADC reading interval
 * 
 * @return Current reading interval in milliseconds
 */
uint32_t adc_thread_get_interval(void);

/**
 * @brief Set the ADC averaging count
 * 
 * Sets the number of samples to average for each ADC reading.
 * Higher values provide better noise reduction but take longer to read.
 * 
 * @param count Number of samples to average (1-255, default: 1)
 * @return 0 on success, negative error code on failure
 */
int adc_thread_set_average_count(uint8_t count);

/**
 * @brief Get the ADC averaging count
 * 
 * @return Current averaging count (number of samples averaged)
 */
uint8_t adc_thread_get_average_count(void);

/**
 * @brief Set the ADC USB logging state
 * 
 * Enables or disables sending ADC data over USB. When enabled, ADC readings
 * are published to the USB output channel. When disabled, ADC data is still
 * available on the adc_data_chan but not sent over USB.
 * 
 * @param enable true to enable USB logging, false to disable
 * @return 0 on success, negative error code on failure
 */
int adc_thread_set_usb_log(bool enable);

/**
 * @brief Get the ADC USB logging state
 * 
 * @return true if USB logging is enabled, false otherwise
 */
bool adc_thread_get_usb_log(void);

/**
 * @brief Set the ADC angle conversion state
 * 
 * Enables or disables conversion of ADC values to angles. When enabled, ADC readings
 * are converted to angles using calibration data. When disabled, all angles are set to zero.
 * 
 * @param enable true to enable angle conversion, false to disable
 * @return 0 on success, negative error code on failure
 */
int adc_thread_set_angle_conversion(bool enable);

/**
 * @brief Get the ADC angle conversion state
 * 
 * @return true if angle conversion is enabled, false otherwise
 */
bool adc_thread_get_angle_conversion(void);

#endif /* ADC_THREAD_H */

