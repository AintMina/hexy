#ifndef TEST_LED_BLINK_H
#define TEST_LED_BLINK_H

/**
 * @brief Initialize the test LED blink module
 * 
 * Sets up the test thread that blinks LED0 via ZBUS.
 * The thread will only run in active modes (not SLEEP or IDLE).
 * 
 * @return 0 on success, negative error code on failure
 */
int test_led_blink_init(void);

#endif /* TEST_LED_BLINK_H */

