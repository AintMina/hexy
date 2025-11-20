#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "cd74hc4067.h"

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

#define MUX_NODE DT_ALIAS(mux0)
#define MUX_COMMON_NODE DT_ALIAS(mux_common)

static struct gpio_dt_spec mux_common;

void main(void)
{
	const struct device *mux;
	uint8_t channel = 0U;
	int ret;

	if (!DT_NODE_HAS_STATUS(MUX_NODE, okay)) {
		LOG_ERR("mux0 alias is missing or disabled in devicetree");
		return;
	}

	if (!DT_NODE_HAS_STATUS(MUX_COMMON_NODE, okay)) {
		LOG_ERR("mux_common alias is missing or disabled in devicetree");
		return;
	}

	mux = DEVICE_DT_GET(MUX_NODE);
	if (!device_is_ready(mux)) {
		LOG_ERR("cd74hc4067 device is not ready");
		return;
	}

	mux_common = (struct gpio_dt_spec)GPIO_DT_SPEC_GET(MUX_COMMON_NODE, gpios);
	if (!device_is_ready(mux_common.port)) {
		LOG_ERR("Mux common GPIO port is not ready");
		return;
	}

	ret = gpio_pin_configure_dt(&mux_common, GPIO_OUTPUT_INACTIVE);
	if (ret != 0) {
		LOG_ERR("Failed to configure mux common pin (%d)", ret);
		return;
	}

	ret = cd74hc4067_enable(mux);
	if ((ret != 0) && (ret != -ENOTSUP)) {
		LOG_ERR("Failed to enable multiplexer (%d)", ret);
		return;
	}

	LOG_INF("Blinking sequentially across mux channels");

	while (true) {
		ret = cd74hc4067_select_channel(mux, channel);
		if (ret != 0) {
			LOG_ERR("Failed to select channel %u (%d)", channel, ret);
			break;
		}
		k_msleep(10);

		gpio_pin_set_dt(&mux_common, 1);
		k_msleep(150);
		gpio_pin_set_dt(&mux_common, 0);
		k_msleep(150);

		channel = (channel + 1U) % 16U;
	}
}

