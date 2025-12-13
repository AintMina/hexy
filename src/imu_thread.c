#include "imu_thread.h"
#include "robot_data.h"
#include "zbus_message.h"
#include "command_message.h"
#include "device_settings.h"

#include <zephyr/kernel.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/logging/log.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <errno.h>
#include <stdbool.h>
#include <string.h>

LOG_MODULE_REGISTER(imu_thread, LOG_LEVEL_INF);

/* Device tree nodes */
#define I2C_NODE DT_NODELABEL(i2c0)
#define IMU_NODE DT_ALIAS(imu)
#define IMU_INT1_NODE DT_ALIAS(imu_int1)  /* DT_ALIAS converts hyphens to underscores */
#define IMU_I2C_ADDR 0x68

/* ICM45686 Register addresses (Bank 0) - from reference code */
#define IOC_PAD_SCENARIO           0x2F
#define IOC_PAD_SCENARIO_AUX_OVRD  0x30
#define PWR_MGMT0                  0x10
#define ACCEL_CONFIG0              0x1B
#define ACCEL_CONFIG1              0x1E  /* Accelerometer LPF configuration */
#define GYRO_CONFIG0               0x1C
#define GYRO_CONFIG1               0x1F  /* Gyroscope LPF configuration */
#define FIFO_CONFIG0               0x1D
#define INT1_CONFIG0               0x16
#define ACCEL_DATA_X1              0x00
#define ACCEL_DATA_X0              0x01
#define ACCEL_DATA_Y1              0x02
#define ACCEL_DATA_Y0              0x03
#define ACCEL_DATA_Z1              0x04
#define ACCEL_DATA_Z0              0x05
#define GYRO_DATA_X1               0x06
#define GYRO_DATA_X0               0x07
#define GYRO_DATA_Y1               0x08
#define GYRO_DATA_Y0               0x09
#define GYRO_DATA_Z1               0x0A
#define GYRO_DATA_Z0               0x0B
#define TEMP_DATA1                 0x0C
#define TEMP_DATA0                 0x0D

/* Thread stack and control block */
#define IMU_THREAD_STACK_SIZE 1536
K_THREAD_STACK_DEFINE(imu_thread_stack, IMU_THREAD_STACK_SIZE);
static struct k_thread imu_thread_data;

/* Thread ID */
static k_tid_t imu_thread_id = NULL;

/* Thread state */
static bool imu_accel_enabled = false;
static bool imu_gyro_enabled = false;
static bool imu_usb_log_enabled = false;  /* Enable/disable USB logging */
static struct k_mutex imu_state_mutex;

/* I2C device */
static const struct device *i2c_dev = NULL;

/* GPIO device for INT1 interrupt - use alias like LEDs */
static const struct gpio_dt_spec int1_gpio = GPIO_DT_SPEC_GET(IMU_INT1_NODE, gpios);

/* Semaphore to signal data ready from interrupt */
static struct k_sem imu_data_ready_sem;

/* GPIO callback structure */
static struct gpio_callback int1_gpio_cb;

/**
 * @brief Write a register
 */
static int imu_write_reg(uint8_t reg, uint8_t value) {
	uint8_t buf[2] = {reg, value};
	return i2c_write(i2c_dev, buf, 2, IMU_I2C_ADDR);
}

/**
 * @brief Read a register
 * Uses i2c_write_read to perform write-then-read transaction
 */
static int imu_read_reg(uint8_t reg, uint8_t *value) {
	return i2c_write_read(i2c_dev, IMU_I2C_ADDR, &reg, 1, value, 1);
}

/**
 * @brief Read multiple registers
 * Uses i2c_write_read to perform write-then-read transaction
 * Following reference code pattern: write register address, then read data
 */
static int imu_read_regs(uint8_t reg, uint8_t *data, uint8_t len) {
	return i2c_write_read(i2c_dev, IMU_I2C_ADDR, &reg, 1, data, len);
}

/**
 * @brief Configure IMU using settings from device_settings
 * Based on reference code from i2c_test
 */
static int imu_configure(void) {
	int ret;
	uint8_t accel_pwr_mode, accel_odr, accel_fs, accel_lpf;
	uint8_t gyro_pwr_mode, gyro_odr, gyro_fs, gyro_lpf;

	/* Get settings from device_settings */
	ret = device_settings_get_imu_accel_pwr_mode(&accel_pwr_mode);
	if (ret != 0) {
		LOG_ERR("Failed to get accel power mode: %d", ret);
		return ret;
	}
	ret = device_settings_get_imu_accel_odr(&accel_odr);
	if (ret != 0) {
		LOG_ERR("Failed to get accel ODR: %d", ret);
		return ret;
	}
	ret = device_settings_get_imu_accel_fs(&accel_fs);
	if (ret != 0) {
		LOG_ERR("Failed to get accel FS: %d", ret);
		return ret;
	}
	ret = device_settings_get_imu_accel_lpf(&accel_lpf);
	if (ret != 0) {
		LOG_ERR("Failed to get accel LPF: %d", ret);
		return ret;
	}
	ret = device_settings_get_imu_gyro_pwr_mode(&gyro_pwr_mode);
	if (ret != 0) {
		LOG_ERR("Failed to get gyro power mode: %d", ret);
		return ret;
	}
	ret = device_settings_get_imu_gyro_odr(&gyro_odr);
	if (ret != 0) {
		LOG_ERR("Failed to get gyro ODR: %d", ret);
		return ret;
	}
	ret = device_settings_get_imu_gyro_fs(&gyro_fs);
	if (ret != 0) {
		LOG_ERR("Failed to get gyro FS: %d", ret);
		return ret;
	}
	ret = device_settings_get_imu_gyro_lpf(&gyro_lpf);
	if (ret != 0) {
		LOG_ERR("Failed to get gyro LPF: %d", ret);
		return ret;
	}

	/* Initialize IMU following reference code sequence */
	/* 1. IOC_PAD_SCENARIO */
	ret = imu_write_reg(IOC_PAD_SCENARIO, 0x00);
	if (ret != 0) {
		LOG_ERR("Failed to write IOC_PAD_SCENARIO: %d", ret);
		return ret;
	}
	k_msleep(20);

	/* 2. IOC_PAD_SCENARIO_AUX_OVRD */
	ret = imu_write_reg(IOC_PAD_SCENARIO_AUX_OVRD, 0x00);
	if (ret != 0) {
		LOG_ERR("Failed to write IOC_PAD_SCENARIO_AUX_OVRD: %d", ret);
		return ret;
	}
	k_msleep(20);

	/* 3. PWR_MGMT0: accel_mode (bits 0-1), gyro_mode (bits 2-3)
	 * Working reference uses 0x0A = 0b00001010 = accel mode 2 (LP), gyro mode 2 (LP)
	 * But we use settings from device_settings for flexibility
	 */
	uint8_t pwr_mgmt0_val = (accel_pwr_mode & 0x03) | ((gyro_pwr_mode & 0x03) << 2);
	ret = imu_write_reg(PWR_MGMT0, pwr_mgmt0_val);
	if (ret != 0) {
		LOG_ERR("Failed to write PWR_MGMT0: %d", ret);
		return ret;
	}
	k_msleep(20);

	/* 4. ACCEL_CONFIG0: ODR (bits 0-3), FS (bits 5-7)
	 * Working reference uses 0x0F = 0b00001111 = ODR 0xF (1.5625 Hz), FS 0x0
	 * Format: ODR in bits [3:0], FS in bits [7:5]
	 */
	uint8_t accel_config0_val = (accel_odr & 0x0F) | ((accel_fs & 0x07) << 5);
	ret = imu_write_reg(ACCEL_CONFIG0, accel_config0_val);
	if (ret != 0) {
		LOG_ERR("Failed to write ACCEL_CONFIG0: %d", ret);
		return ret;
	}
	k_msleep(20);

	/* 5. GYRO_CONFIG0: ODR (bits 0-3), FS (bits 5-7)
	 * Working reference uses 0x0F = 0b00001111 = ODR 0xF (1.5625 Hz), FS 0x0
	 * Format: ODR in bits [3:0], FS in bits [7:5]
	 */
	uint8_t gyro_config0_val = (gyro_odr & 0x0F) | ((gyro_fs & 0x07) << 5);
	ret = imu_write_reg(GYRO_CONFIG0, gyro_config0_val);
	if (ret != 0) {
		LOG_ERR("Failed to write GYRO_CONFIG0: %d", ret);
		return ret;
	}
	k_msleep(20);

	/* 6. ACCEL_CONFIG1: LPF bandwidth (bits [2:0] = ACCEL_UI_FILT_BW)
	 * Format: LPF in bits [2:0], other bits should be 0
	 */
	uint8_t accel_config1_val = accel_lpf & 0x07;
	ret = imu_write_reg(ACCEL_CONFIG1, accel_config1_val);
	if (ret != 0) {
		LOG_ERR("Failed to write ACCEL_CONFIG1: %d", ret);
		return ret;
	}
	k_msleep(20);

	/* 7. GYRO_CONFIG1: LPF bandwidth (bits [2:0] = GYRO_UI_FILT_BW)
	 * Format: LPF in bits [2:0], other bits should be 0
	 */
	uint8_t gyro_config1_val = gyro_lpf & 0x07;
	ret = imu_write_reg(GYRO_CONFIG1, gyro_config1_val);
	if (ret != 0) {
		LOG_ERR("Failed to write GYRO_CONFIG1: %d", ret);
		return ret;
	}
	k_msleep(20);

	/* 8. FIFO_CONFIG0 (optional, set to default) */
	ret = imu_write_reg(FIFO_CONFIG0, 0x47);  /* Default from reference */
	if (ret != 0) {
		LOG_ERR("Failed to write FIFO_CONFIG0: %d", ret);
		return ret;
	}
	k_msleep(20);

	/* 9. INT1_CONFIG0: Configure INT1 for data ready interrupt
	 * Reference code uses 0x04 (0b00000100) - bit 2 set
	 * This enables the data ready interrupt on INT1 pin
	 */
	ret = imu_write_reg(INT1_CONFIG0, 0x04);  /* Enable data ready interrupt (matches reference exactly) */
	if (ret != 0) {
		LOG_ERR("Failed to write INT1_CONFIG0: %d", ret);
		return ret;
	}
	k_msleep(20);

	LOG_INF("IMU configured: accel_pwr=%d, accel_odr=0x%02X, accel_fs=0x%02X, accel_lpf=%d, gyro_pwr=%d, gyro_odr=0x%02X, gyro_fs=%d, gyro_lpf=%d",
		accel_pwr_mode, accel_odr, accel_fs, accel_lpf, gyro_pwr_mode, gyro_odr, gyro_fs, gyro_lpf);

	return 0;
}

/**
 * @brief Convert ODR value to polling interval in milliseconds
 * 
 * ODR values and their corresponding frequencies (from ICM45686 datasheet):
 * 0x3 = 6.4 kHz    -> 0.156 ms (use 1 ms minimum)
 * 0x4 = 3.2 kHz    -> 0.312 ms (use 1 ms minimum)
 * 0x5 = 1.6 kHz    -> 0.625 ms (use 1 ms minimum)
 * 0x6 = 800 Hz     -> 1.25 ms (use 1 ms minimum)
 * 0x7 = 400 Hz     -> 2.5 ms (use 1 ms minimum)
 * 0x8 = 200 Hz     -> 5 ms
 * 0x9 = 100 Hz     -> 10 ms
 * 0xA = 50 Hz      -> 20 ms
 * 0xB = 25 Hz      -> 40 ms
 * 0xC = 12.5 Hz    -> 80 ms
 * 0xD = 6.25 Hz    -> 160 ms
 * 0xE = 3.125 Hz   -> 320 ms
 * 0xF = 1.5625 Hz  -> 640 ms
 * 
 * @param odr ODR value (0x3-0xF)
 * @return Polling interval in milliseconds (minimum 1ms)
 */
static uint32_t odr_to_interval_ms(uint8_t odr) {
	switch (odr) {
		case 0x3: return 1;  /* 6.4 kHz - minimum 1ms */
		case 0x4: return 1;  /* 3.2 kHz - minimum 1ms */
		case 0x5: return 1;  /* 1.6 kHz - minimum 1ms */
		case 0x6: return 1;  /* 800 Hz - minimum 1ms */
		case 0x7: return 1;  /* 400 Hz - minimum 1ms */
		case 0x8: return 5;  /* 200 Hz */
		case 0x9: return 10; /* 100 Hz */
		case 0xA: return 20; /* 50 Hz */
		case 0xB: return 40; /* 25 Hz */
		case 0xC: return 80; /* 12.5 Hz */
		case 0xD: return 160; /* 6.25 Hz */
		case 0xE: return 320; /* 3.125 Hz */
		case 0xF: return 640; /* 1.5625 Hz */
		default:
			return 1;  /* Minimum 1ms for unknown rates */
	}
}

/**
 * @brief Reconfigure IMU with current settings from device_settings
 */
int imu_thread_reconfigure(void) {
	return imu_configure();
}

/**
 * @brief GPIO interrupt callback for INT1 data ready
 * 
 * Note: This runs in interrupt context, so keep it minimal.
 * The semaphore is binary (max count 1), so multiple rapid interrupts
 * won't accumulate - only one will be pending.
 */
static void imu_int1_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	
	/* Signal that data is ready - use try_give to avoid blocking in ISR */
	/* If semaphore is already given, this will return -EAGAIN, which is fine */
	k_sem_give(&imu_data_ready_sem);
}

/**
 * @brief IMU thread entry point
 * 
 * This thread reads IMU data when data ready interrupt is triggered.
 */
static void imu_thread_entry(void *p1, void *p2, void *p3) {
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	uint8_t data[6];
	int16_t accel[3];
	int16_t gyro[3];
	int16_t temp;

	while (1) {
		/* Get state variables */
		bool accel_enabled = false;
		bool gyro_enabled = false;
		bool usb_log_enabled = false;
		k_mutex_lock(&imu_state_mutex, K_FOREVER);
		accel_enabled = imu_accel_enabled;
		gyro_enabled = imu_gyro_enabled;
		usb_log_enabled = imu_usb_log_enabled;
		k_mutex_unlock(&imu_state_mutex);

		/* If both sensors are disabled, exit thread */
		if (!accel_enabled && !gyro_enabled) {
			break;
		}

		/* Wait for data ready interrupt (with timeout as fallback) */
		/* Use a long timeout (10 seconds) as fallback, but normally interrupt will fire */
		if (k_sem_take(&imu_data_ready_sem, K_SECONDS(10)) != 0) {
			LOG_WRN("Timeout waiting for IMU data ready interrupt");
			continue;
		}

		/* Disable interrupt immediately to prevent re-triggering while processing
		 * The interrupt is level-triggered and will stay high until data is read
		 */
		gpio_pin_interrupt_configure_dt(&int1_gpio, GPIO_INT_DISABLE);

		/* Get timestamp for this reading */
		uint32_t timestamp_ms = k_uptime_get_32();

		/* Read accelerometer if enabled - reading data registers clears the interrupt
		 * Following reference code: read immediately when interrupt fires
		 * Note: ICM45686 stores data as high byte first (big-endian)
		 * Register 0x00 = ACCEL_DATA_X1 (high byte), 0x01 = ACCEL_DATA_X0 (low byte)
		 * However, I2C read may return bytes in different order, so we swap if needed
		 */
		if (accel_enabled) {
			if (imu_read_regs(ACCEL_DATA_X1, data, 6) == 0) {
				/* Try swapped byte order: data[1] = high byte, data[0] = low byte */
				accel[0] = (int16_t)((data[1] << 8) | data[0]);
				accel[1] = (int16_t)((data[3] << 8) | data[2]);
				accel[2] = (int16_t)((data[5] << 8) | data[4]);
				LOG_DBG("Accel: X=%d, Y=%d, Z=%d", accel[0], accel[1], accel[2]);
				/* Write to robot_data */
				robot_data_set_imu_accel(timestamp_ms, accel);
			} else {
				LOG_WRN("Failed to read accelerometer data");
			}
		}

		/* Read gyroscope if enabled */
		if (gyro_enabled) {
			if (imu_read_regs(GYRO_DATA_X1, data, 6) == 0) {
				/* Try swapped byte order: data[1] = high byte, data[0] = low byte */
				gyro[0] = (int16_t)((data[1] << 8) | data[0]);
				gyro[1] = (int16_t)((data[3] << 8) | data[2]);
				gyro[2] = (int16_t)((data[5] << 8) | data[4]);
				LOG_DBG("Gyro: X=%d, Y=%d, Z=%d", gyro[0], gyro[1], gyro[2]);
				/* Write to robot_data */
				robot_data_set_imu_gyro(timestamp_ms, gyro);
			} else {
				LOG_WRN("Failed to read gyroscope data");
			}
		}

		/* Re-enable interrupt after reading data (which clears the interrupt in the IMU) */
		/* Small delay to ensure interrupt has cleared in IMU before re-enabling */
		k_msleep(1);
		gpio_pin_interrupt_configure_dt(&int1_gpio, GPIO_INT_EDGE_RISING);

		/* Publish to USB if enabled and at least one sensor is enabled */
		if (usb_log_enabled && (accel_enabled || gyro_enabled)) {
			struct imu_data_t imu_data;
			if (robot_data_get_imu_data(&imu_data) == 0) {
				struct usb_output_message usb_output_msg;
				uint8_t response_data[16];

				/* Pack timestamp (4 bytes, little-endian) */
				memcpy(&response_data[0], &imu_data.timestamp_ms, sizeof(uint32_t));

				/* Pack accelerometer data (6 bytes, 3 x int16_t, little-endian) */
				memcpy(&response_data[4], imu_data.accel, sizeof(imu_data.accel));

				/* Pack gyroscope data (6 bytes, 3 x int16_t, little-endian) */
				memcpy(&response_data[10], imu_data.gyro, sizeof(imu_data.gyro));

				/* Create and send response message */
				command_create_message(&usb_output_msg.cmd_msg, sizeof(response_data), GET_IMU_DATA, response_data);
				zbus_chan_pub(&usb_output_chan, &usb_output_msg, K_NO_WAIT);
			}
		}

		/* No sleep needed - we wait on interrupt semaphore */
	}

	/* Thread exiting - clear thread ID */
	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	imu_thread_id = NULL;
	k_mutex_unlock(&imu_state_mutex);
}

/**
 * @brief Create and start the IMU thread
 */
static int imu_thread_create(void) {
	if (imu_thread_id != NULL) {
		return 0;
	}

	imu_thread_id = k_thread_create(
		&imu_thread_data,
		imu_thread_stack,
		K_THREAD_STACK_SIZEOF(imu_thread_stack),
		imu_thread_entry,
		NULL, NULL, NULL,
		5,
		0,
		K_NO_WAIT
	);

	if (imu_thread_id == NULL) {
		LOG_ERR("Failed to create IMU thread");
		return -ENOMEM;
	}

	return 0;
}

int imu_thread_init(void) {
	int ret;

	/* Initialize mutex */
	k_mutex_init(&imu_state_mutex);

	/* Initialize semaphore for data ready interrupt - binary semaphore (max count 1) */
	/* This prevents accumulation of multiple rapid interrupts */
	k_sem_init(&imu_data_ready_sem, 0, 1);

	/* Get I2C device */
	i2c_dev = DEVICE_DT_GET(I2C_NODE);
	if (i2c_dev == NULL || !device_is_ready(i2c_dev)) {
		LOG_ERR("I2C device not ready");
		return -ENODEV;
	}

	LOG_INF("I2C device ready");

	/* Don't configure IMU here - it will be configured when sensors are enabled
	 * This prevents sending configuration twice
	 */

	/* Configure INT1 GPIO interrupt - use alias */
	if (!device_is_ready(int1_gpio.port)) {
		LOG_ERR("INT1 GPIO device not ready");
		return -ENODEV;
	}

	/* Configure GPIO as input with pull-up (IMU INT1 is active high, needs pull-up when inactive) */
	ret = gpio_pin_configure_dt(&int1_gpio, GPIO_INPUT | GPIO_PULL_UP);
	if (ret != 0) {
		LOG_ERR("Failed to configure INT1 GPIO: %d", ret);
		return ret;
	}

	/* Configure interrupt on rising edge (data ready goes high)
	 * Note: Must be edge-triggered, not level-triggered, to avoid continuous firing
	 */
	ret = gpio_pin_interrupt_configure_dt(&int1_gpio, GPIO_INT_EDGE_RISING);
	if (ret != 0) {
		LOG_ERR("Failed to configure INT1 GPIO interrupt: %d", ret);
		return ret;
	}

	gpio_init_callback(&int1_gpio_cb, imu_int1_callback, BIT(int1_gpio.pin));
	ret = gpio_add_callback(int1_gpio.port, &int1_gpio_cb);
	if (ret != 0) {
		LOG_ERR("Failed to add INT1 GPIO callback: %d", ret);
		return ret;
	}

	LOG_INF("INT1 GPIO interrupt configured (GPIO %d, pin %d, flags 0x%x)", 
		int1_gpio.pin, int1_gpio.pin, int1_gpio.dt_flags);

	/* IMU starts with both sensors disabled by default */
	imu_accel_enabled = false;
	imu_gyro_enabled = false;

	LOG_INF("IMU thread module initialized");
	return 0;
}

int imu_thread_enable_accel(void) {
	int ret;

	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	if (imu_accel_enabled) {
		k_mutex_unlock(&imu_state_mutex);
		return 0;
	}
	imu_accel_enabled = true;
	k_mutex_unlock(&imu_state_mutex);

	/* Reconfigure IMU to enable accelerometer */
	ret = imu_configure();
	if (ret != 0) {
		LOG_ERR("Failed to configure IMU for accelerometer: %d", ret);
		return ret;
	}

	ret = imu_thread_create();
	if (ret != 0) {
		LOG_ERR("Failed to create IMU thread: %d", ret);
		return ret;
	}

	LOG_INF("Accelerometer enabled");
	return 0;
}

int imu_thread_disable_accel(void) {
	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	if (!imu_accel_enabled) {
		k_mutex_unlock(&imu_state_mutex);
		return 0;
	}
	imu_accel_enabled = false;
	k_mutex_unlock(&imu_state_mutex);

	/* Reconfigure IMU to disable accelerometer */
	imu_configure();

	LOG_INF("Accelerometer disabled");
	return 0;
}

bool imu_thread_is_accel_enabled(void) {
	bool enabled;
	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	enabled = imu_accel_enabled;
	k_mutex_unlock(&imu_state_mutex);
	return enabled;
}

int imu_thread_enable_gyro(void) {
	int ret;

	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	if (imu_gyro_enabled) {
		k_mutex_unlock(&imu_state_mutex);
		return 0;
	}
	imu_gyro_enabled = true;
	k_mutex_unlock(&imu_state_mutex);

	/* Reconfigure IMU to enable gyroscope */
	ret = imu_configure();
	if (ret != 0) {
		LOG_ERR("Failed to configure IMU for gyroscope: %d", ret);
		return ret;
	}

	ret = imu_thread_create();
	if (ret != 0) {
		LOG_ERR("Failed to create IMU thread: %d", ret);
		return ret;
	}

	LOG_INF("Gyroscope enabled");
	return 0;
}

int imu_thread_disable_gyro(void) {
	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	if (!imu_gyro_enabled) {
		k_mutex_unlock(&imu_state_mutex);
		return 0;
	}
	imu_gyro_enabled = false;
	k_mutex_unlock(&imu_state_mutex);

	/* Reconfigure IMU to disable gyroscope */
	imu_configure();

	LOG_INF("Gyroscope disabled");
	return 0;
}

bool imu_thread_is_gyro_enabled(void) {
	bool enabled;
	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	enabled = imu_gyro_enabled;
	k_mutex_unlock(&imu_state_mutex);
	return enabled;
}

int imu_thread_set_usb_log(bool enable) {
	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	imu_usb_log_enabled = enable;
	k_mutex_unlock(&imu_state_mutex);

	LOG_INF("IMU USB logging %s", enable ? "enabled" : "disabled");
	return 0;
}

bool imu_thread_get_usb_log(void) {
	bool enabled;
	k_mutex_lock(&imu_state_mutex, K_FOREVER);
	enabled = imu_usb_log_enabled;
	k_mutex_unlock(&imu_state_mutex);
	return enabled;
}
