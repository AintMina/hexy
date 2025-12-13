#include "dma_logger.h"
#include "robot_data.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/devicetree.h>
#include <string.h>
#include <errno.h>

LOG_MODULE_REGISTER(dma_logger, LOG_LEVEL_INF);

/* DMA device tree node */
#define DMA_NODE DT_NODELABEL(dma)
#define DMA_CHANNEL 0

/* DMA device */
static const struct device *dma_dev = DEVICE_DT_GET(DMA_NODE);

/* Size of robot_log_data_t structure */
#define ROBOT_LOG_DATA_SIZE (sizeof(struct robot_log_data_t))

/* Reserved memory size from device tree (64KB) */
#define RESERVED_MEMORY_SIZE_KB 64
#define RESERVED_MEMORY_SIZE (RESERVED_MEMORY_SIZE_KB * 1024)

/* Calculate max entries */
#define MAX_ENTRIES (RESERVED_MEMORY_SIZE / ROBOT_LOG_DATA_SIZE)

/* Reserved memory buffer - placed in GENERIC_DATA section via linker */
static char __attribute__((section("GENERIC_DATA"))) reserved_memory_buffer[RESERVED_MEMORY_SIZE];

/* Reserved memory address and size */
#define RESERVED_MEMORY_ADDR ((uint32_t)reserved_memory_buffer)

/* Logging state */
static volatile bool logging_enabled = false;
static volatile uint32_t current_position = 0;
static volatile bool dma_transfer_in_progress = false;
static volatile bool dma_transfer_complete = false;

/* Mutex for state management (not for DMA operations) */
static struct k_mutex state_mutex;

/* Initialization flag */
static bool initialized = false;

/**
 * @brief DMA transfer completion callback
 */
static void dma_callback(const struct device *dev, void *user_data,
			 uint32_t channel, int status)
{
	if (status == 0) {
		dma_transfer_complete = true;
	} else {
		LOG_ERR("DMA transfer failed with status: %d", status);
	}
}

/**
 * @brief Perform DMA memory-to-memory transfer
 * @param src_addr Source address (robot_log_data)
 * @param dest_addr Destination address in reserved memory
 * @return 0 on success, negative error code on failure
 */
static int perform_dma_transfer(uint32_t src_addr, uint32_t dest_addr)
{
	struct dma_config dma_cfg = {0};
	struct dma_block_config dma_block_cfg = {0};
	int ret;

	/* Configure DMA block */
	dma_block_cfg.block_size = ROBOT_LOG_DATA_SIZE;
	dma_block_cfg.source_address = src_addr;
	dma_block_cfg.dest_address = dest_addr;
	dma_block_cfg.source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	dma_block_cfg.dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;

	/* Configure DMA channel */
	dma_cfg.channel_direction = MEMORY_TO_MEMORY;
	dma_cfg.source_data_size = 1;  /* 1 byte */
	dma_cfg.dest_data_size = 1;     /* 1 byte */
	dma_cfg.source_burst_length = 1;
	dma_cfg.dest_burst_length = 1;
	dma_cfg.block_count = 1;
	dma_cfg.head_block = &dma_block_cfg;
	dma_cfg.dma_callback = dma_callback;
	dma_cfg.complete_callback_en = 1;

	/* Configure DMA channel */
	ret = dma_config(dma_dev, DMA_CHANNEL, &dma_cfg);
	if (ret != 0) {
		LOG_ERR("Failed to configure DMA channel: %d", ret);
		return ret;
	}

	/* Reset completion flag */
	dma_transfer_complete = false;
	dma_transfer_in_progress = true;

	/* Start DMA transfer */
	ret = dma_start(dma_dev, DMA_CHANNEL);
	if (ret != 0) {
		LOG_ERR("Failed to start DMA transfer: %d", ret);
		dma_transfer_in_progress = false;
		return ret;
	}

	/* Wait for transfer completion (with timeout) */
	uint32_t timeout_ms = 100;  /* 100ms timeout */
	uint32_t start_time = k_uptime_get_32();
	while (!dma_transfer_complete) {
		if (k_uptime_get_32() - start_time > timeout_ms) {
			LOG_ERR("DMA transfer timeout");
			dma_transfer_in_progress = false;
			return -ETIMEDOUT;
		}
		k_yield();
	}

	dma_transfer_in_progress = false;
	return 0;
}

int dma_logger_init(void)
{
	int ret;

	if (initialized) {
		return 0;
	}

	/* Initialize mutex */
	k_mutex_init(&state_mutex);

	/* Check if DMA device is ready */
	if (!device_is_ready(dma_dev)) {
		LOG_ERR("DMA device not ready");
		return -ENODEV;
	}

	/* Log buffer information */
	LOG_INF("DMA logger initialized");
	LOG_INF("Reserved memory size: %u bytes", RESERVED_MEMORY_SIZE);
	LOG_INF("Robot log data size: %u bytes", ROBOT_LOG_DATA_SIZE);
	LOG_INF("Max entries: %u", MAX_ENTRIES);

	initialized = true;
	return 0;
}

int dma_logger_enable(void)
{
	if (!initialized) {
		LOG_ERR("DMA logger not initialized");
		return -EINVAL;
	}

	k_mutex_lock(&state_mutex, K_FOREVER);
	
	/* Reset position when enabling */
	current_position = 0;
	logging_enabled = true;
	
	k_mutex_unlock(&state_mutex);

	LOG_INF("DMA logging enabled");
	return 0;
}

int dma_logger_disable(void)
{
	if (!initialized) {
		return -EINVAL;
	}

	k_mutex_lock(&state_mutex, K_FOREVER);
	logging_enabled = false;
	k_mutex_unlock(&state_mutex);

	LOG_INF("DMA logging disabled");
	return 0;
}

bool dma_logger_is_enabled(void)
{
	bool enabled;
	k_mutex_lock(&state_mutex, K_FOREVER);
	enabled = logging_enabled;
	k_mutex_unlock(&state_mutex);
	return enabled;
}

int dma_logger_trigger_transfer(void)
{
	int ret;
	uint32_t position;
	bool enabled;
	struct robot_log_data_t log_data;

	if (!initialized) {
		return -EINVAL;
	}

	/* Check if logging is enabled */
	k_mutex_lock(&state_mutex, K_FOREVER);
	enabled = logging_enabled;
	position = current_position;
	k_mutex_unlock(&state_mutex);

	if (!enabled) {
		/* Logging disabled, nothing to do */
		return 0;
	}

	/* Check if buffer is full */
	if (position >= MAX_ENTRIES) {
		LOG_WRN("DMA log buffer full, disabling logging");
		dma_logger_disable();
		return -ENOSPC;
	}

	/* Check if previous transfer is still in progress */
	if (dma_transfer_in_progress) {
		/* Skip this transfer if previous one is still running */
		LOG_DBG("DMA transfer in progress, skipping");
		return -EBUSY;
	}

	/* Read robot_log_data (with mutex from robot_data module) */
	ret = robot_data_get_adc_log_data(&log_data);
	if (ret != 0) {
		LOG_ERR("Failed to get robot log data: %d", ret);
		return ret;
	}

	/* Calculate destination address */
	uint32_t dest_addr = RESERVED_MEMORY_ADDR + (position * ROBOT_LOG_DATA_SIZE);

	/* Perform DMA transfer */
	ret = perform_dma_transfer((uint32_t)&log_data, dest_addr);
	if (ret != 0) {
		LOG_ERR("DMA transfer failed: %d", ret);
		return ret;
	}

	/* Update position */
	k_mutex_lock(&state_mutex, K_FOREVER);
	current_position++;
	position = current_position;
	
	/* Check if buffer is now full */
	if (position >= MAX_ENTRIES) {
		LOG_WRN("DMA log buffer full after transfer, disabling logging");
		logging_enabled = false;
	}
	k_mutex_unlock(&state_mutex);

	LOG_DBG("DMA transfer completed, position: %u/%u", position, MAX_ENTRIES);

	return 0;
}

uint32_t dma_logger_get_position(void)
{
	uint32_t position;
	k_mutex_lock(&state_mutex, K_FOREVER);
	position = current_position;
	k_mutex_unlock(&state_mutex);
	return position;
}

uint32_t dma_logger_get_max_entries(void)
{
	return MAX_ENTRIES;
}

int dma_logger_get_entry(uint32_t index, struct robot_log_data_t *log_data)
{
	uint32_t position;

	if (!initialized) {
		return -EINVAL;
	}

	if (log_data == NULL) {
		return -EINVAL;
	}

	/* Get current position */
	k_mutex_lock(&state_mutex, K_FOREVER);
	position = current_position;
	k_mutex_unlock(&state_mutex);

	/* Check if index is valid */
	if (index >= position) {
		LOG_ERR("Log entry index %u out of range (max: %u)", index, position);
		return -EINVAL;
	}

	/* Calculate source address in reserved memory */
	uint32_t src_addr = RESERVED_MEMORY_ADDR + (index * ROBOT_LOG_DATA_SIZE);

	/* Copy data from reserved memory buffer */
	memcpy(log_data, (void *)src_addr, ROBOT_LOG_DATA_SIZE);

	return 0;
}

int dma_logger_get_status(uint32_t *position, uint32_t *max_entries, bool *enabled)
{
	if (!initialized) {
		return -EINVAL;
	}

	if (position == NULL || max_entries == NULL || enabled == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&state_mutex, K_FOREVER);
	*position = current_position;
	*enabled = logging_enabled;
	k_mutex_unlock(&state_mutex);

	*max_entries = MAX_ENTRIES;

	return 0;
}

