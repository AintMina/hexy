/**
 * @file mux.c
 * @brief Multiplexer HAL implementation
 */

#include <errno.h>
#include <stdbool.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "cd74hc4067.h"
#include "mux.h"

LOG_MODULE_REGISTER(mux, CONFIG_LOG_DEFAULT_LEVEL);

/* Device tree aliases */
#define MUX_NODE DT_ALIAS(mux0)

/* Static state */
static const struct device *mux_dev;
static bool mux_initialized = false;
static bool mux_enabled_state = false;

int mux_init(void) {
	int ret;

	/* Check if multiplexer device is defined in device tree */
	if (!DT_NODE_HAS_STATUS(MUX_NODE, okay)) {
		LOG_ERR("mux0 alias is missing or disabled in devicetree");
		return -ENODEV;
	}

	/* Get the multiplexer device */
	mux_dev = DEVICE_DT_GET(MUX_NODE);
	if (!device_is_ready(mux_dev)) {
		LOG_ERR("Multiplexer device is not ready");
		return -ENODEV;
	}

	/* Enable the multiplexer device */
	ret = cd74hc4067_enable(mux_dev);
	if ((ret != 0) && (ret != -ENOTSUP)) {
		LOG_ERR("Failed to enable multiplexer (%d)", ret);
		return ret;
	}

	if (ret == 0) {
		mux_enabled_state = true;
	} else {
		/* Device doesn't support enable/disable, consider it always enabled */
		mux_enabled_state = true;
	}

	/* Select channel 0 by default */
	ret = cd74hc4067_select_channel(mux_dev, 0U);
	if (ret != 0) {
		LOG_ERR("Failed to select initial channel (%d)", ret);
		return ret;
	}

	mux_initialized = true;
	LOG_INF("Multiplexer HAL initialized");

	return 0;
}

int mux_select_channel(uint8_t channel) {
	int ret;

	if (!mux_initialized) {
		LOG_ERR("Multiplexer HAL not initialized");
		return -EIO;
	}

	if (channel > 15) {
		LOG_ERR("Invalid channel number: %u (must be 0-15)", channel);
		return -EINVAL;
	}

	ret = cd74hc4067_select_channel(mux_dev, channel);
	if (ret != 0) {
		LOG_ERR("Failed to select channel %u (%d)", channel, ret);
		return ret;
	}

	LOG_DBG("Selected channel %u", channel);
	return 0;
}

uint8_t mux_get_current_channel(void) {
	if (!mux_initialized) {
		return 0xFF;
	}

	return cd74hc4067_get_current_channel(mux_dev);
}

int mux_enable(void) {
	int ret;

	if (!mux_initialized) {
		LOG_ERR("Multiplexer HAL not initialized");
		return -EIO;
	}

	ret = cd74hc4067_enable(mux_dev);
	if ((ret != 0) && (ret != -ENOTSUP)) {
		LOG_ERR("Failed to enable multiplexer (%d)", ret);
		return ret;
	}

	if (ret == 0) {
		mux_enabled_state = true;
	}

	LOG_DBG("Multiplexer enabled");
	return 0;
}

int mux_disable(void) {
	int ret;

	if (!mux_initialized) {
		LOG_ERR("Multiplexer HAL not initialized");
		return -EIO;
	}

	ret = cd74hc4067_disable(mux_dev);
	if ((ret != 0) && (ret != -ENOTSUP)) {
		LOG_ERR("Failed to disable multiplexer (%d)", ret);
		return ret;
	}

	if (ret == 0) {
		mux_enabled_state = false;
	}

	LOG_DBG("Multiplexer disabled");
	return 0;
}

bool mux_is_enabled(void) {
	return mux_initialized && mux_enabled_state;
}

bool mux_is_initialized(void) {
	return mux_initialized;
}

