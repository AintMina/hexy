#ifndef DMA_LOGGER_H
#define DMA_LOGGER_H

#include <stdbool.h>
#include <stdint.h>
#include "robot_data.h"

/**
 * @file dma_logger.h
 * @brief DMA-based data logging module
 * 
 * This module provides DMA-based logging of robot_log_data to SRAM
 * reserved memory area. Logging can be enabled/disabled via command.
 * When the buffer is full, logging automatically disables.
 */

/**
 * @brief Initialize the DMA logger module
 * 
 * Initializes the DMA device and configures the reserved memory buffer.
 * Should be called early in main() before other modules use DMA logger.
 * 
 * @return 0 on success, negative error code on failure
 */
int dma_logger_init(void);

/**
 * @brief Enable DMA logging
 * 
 * Enables logging of robot_log_data to reserved memory.
 * Logging will continue until the buffer is full, at which point
 * it will automatically disable.
 * 
 * @return 0 on success, negative error code on failure
 */
int dma_logger_enable(void);

/**
 * @brief Disable DMA logging
 * 
 * Disables logging of robot_log_data.
 * 
 * @return 0 on success, negative error code on failure
 */
int dma_logger_disable(void);

/**
 * @brief Check if DMA logging is enabled
 * 
 * @return true if enabled, false otherwise
 */
bool dma_logger_is_enabled(void);

/**
 * @brief Trigger DMA transfer of robot_log_data
 * 
 * This function should be called after robot_log_data is updated.
 * It will trigger a DMA transfer if logging is enabled and buffer
 * space is available. If the buffer is full, logging will be disabled.
 * 
 * This function is thread-safe and can be called from interrupt context.
 * 
 * @return 0 on success, negative error code on failure
 */
int dma_logger_trigger_transfer(void);

/**
 * @brief Get current buffer position
 * 
 * Returns the number of entries written to the buffer.
 * 
 * @return Number of entries written (0 to max_entries)
 */
uint32_t dma_logger_get_position(void);

/**
 * @brief Get maximum number of entries that can be stored
 * 
 * @return Maximum number of entries
 */
uint32_t dma_logger_get_max_entries(void);

/**
 * @brief Get a specific log entry from the buffer
 * 
 * Reads a log entry at the specified index from the reserved memory buffer.
 * 
 * @param index Index of the entry to read (0 to position-1)
 * @param log_data Output pointer to store the log data
 * @return 0 on success, negative error code on failure (e.g., -EINVAL if index out of range)
 */
int dma_logger_get_entry(uint32_t index, struct robot_log_data_t *log_data);

/**
 * @brief Get current logging status
 * 
 * Returns the current state of the logging system.
 * 
 * @param position Output pointer to store current position (number of entries written)
 * @param max_entries Output pointer to store maximum number of entries
 * @param enabled Output pointer to store enabled state
 * @return 0 on success, negative error code on failure
 */
int dma_logger_get_status(uint32_t *position, uint32_t *max_entries, bool *enabled);

#endif /* DMA_LOGGER_H */

