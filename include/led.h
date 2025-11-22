#ifndef LED_H
#define LED_H

/**
 * @brief Initialize LED driver
 * 
 * Initializes GPIO for LED0 and LED1, and sets up ZBUS subscriber
 * to listen for LED commands.
 * 
 * @return 0 on success, negative error code on failure
 */
int led_init(void);

#endif /* LED_H */

