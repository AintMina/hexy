/**
 * @file mux.h
 * @brief Multiplexer HAL (Hardware Abstraction Layer)
 *
 * This HAL provides a high-level interface for controlling multiplexer devices
 * in the Zephyr RTOS environment. It abstracts the device-specific driver
 * implementation and provides a clean API for channel selection and control.
 */

#ifndef MUX_H_
#define MUX_H_

#include <stdint.h>
#include <stdbool.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the multiplexer HAL
 *
 * This function initializes the multiplexer device. It must be called before
 * using any other mux functions.
 *
 * @retval 0 On success
 * @retval -ENODEV If the multiplexer device is not found or not ready
 * @retval -EINVAL If the device tree configuration is invalid
 * @retval other Negative errno value on failure
 */
int mux_init(void);

/**
 * @brief Select a multiplexer channel
 *
 * Routes the multiplexer to the specified channel (0-15).
 *
 * @param channel Channel number to select (0-15)
 *
 * @retval 0 On success
 * @retval -EINVAL If the channel number is out of range
 * @retval -ENODEV If the multiplexer device is not ready
 * @retval -EIO If mux_init() has not been called
 * @retval other Negative errno value on failure
 */
int mux_select_channel(uint8_t channel);

/**
 * @brief Get the currently selected channel
 *
 * @return Currently selected channel number (0-15)
 * @retval 0xFF If the multiplexer is not initialized
 */
uint8_t mux_get_current_channel(void);

/**
 * @brief Enable the multiplexer output
 *
 * Enables the multiplexer device. If the device has an enable pin, it will
 * be driven low.
 *
 * @retval 0 On success
 * @retval -ENODEV If the multiplexer device is not ready
 * @retval -EIO If mux_init() has not been called
 * @retval other Negative errno value on failure
 */
int mux_enable(void);

/**
 * @brief Disable the multiplexer output
 *
 * Disables the multiplexer device. If the device has an enable pin, it will
 * be driven high.
 *
 * @retval 0 On success
 * @retval -ENOTSUP If the device does not support enable/disable
 * @retval -ENODEV If the multiplexer device is not ready
 * @retval -EIO If mux_init() has not been called
 * @retval other Negative errno value on failure
 */
int mux_disable(void);

/**
 * @brief Check if the multiplexer is enabled
 *
 * @return true if enabled, false otherwise
 */
bool mux_is_enabled(void);

/**
 * @brief Check if the multiplexer HAL is initialized
 *
 * @return true if initialized, false otherwise
 */
bool mux_is_initialized(void);

#ifdef __cplusplus
}
#endif

#endif /* MUX_H_ */

