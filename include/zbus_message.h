#ifndef ZBUS_MESSAGE_H
#define ZBUS_MESSAGE_H

#include <zephyr/zbus/zbus.h>
#include <stdint.h>
#include <stdbool.h>

#include "command_message.h"
#include "servo_controller.h"
/* ZBUS message definitions for commands starting from LEDS */

/* LEDS command message */
struct leds_message {
	uint8_t led_id;    /* LED ID (0 = LED0, 1 = LED1) */
	bool led_value;   /* LED state (true = ON, false = OFF) */
};

/* VOLTAGE command message (request) */
struct voltage_request_message {
	uint8_t dummy;  /* Empty structs not allowed, use dummy field */
};

/* VOLTAGE response message */
struct voltage_response_message {
	float voltage;
};

/* CURRENT command message (request) */
struct current_request_message {
	uint8_t dummy;  /* Empty structs not allowed, use dummy field */
};

/* CURRENT response message */
struct current_response_message {
	float current;
};

/* SET_MODE command message */
struct set_mode_message {
	uint8_t mode;
};

/* ENABLE_LEG command message */
struct enable_leg_message {
	uint8_t leg_num;
	bool enable;
};

/* SET_LEG_SERVO_OFFSETS command message */
struct set_leg_servo_offsets_message {
	uint8_t leg_num;
	float offsets[3]; /* 3 servo offsets for the leg */
};

/* GET_LEG_SERVO_SETTINGS command message (request) */
struct get_leg_servo_settings_request_message {
	uint8_t leg_num;
};

/* GET_LEG_SERVO_SETTINGS response message */
struct get_leg_servo_settings_response_message {
	uint8_t leg_num;
	float offsets[3]; /* 3 servo offsets for the leg */
};

/* SAVE_SERVO_SETTINGS command message */
struct save_servo_settings_message {
	uint8_t dummy;  /* Empty structs not allowed, use dummy field */
};

/* SET_ADC_INTERVAL command message */
struct set_adc_interval_message {
	uint32_t interval_ms;  /* ADC reading interval in milliseconds */
};

/* SET_ADC_AVERAGE_COUNT command message */
struct set_adc_average_count_message {
	uint8_t count;  /* Number of samples to average (1-255) */
};

/* ADC data message */
#define NUM_ADC_CHANNELS 18
struct adc_data_message {
	uint32_t timestamp_ms;  /* Timestamp in milliseconds */
	int16_t values[NUM_ADC_CHANNELS];  /* 18 ADC channel values */
};

/* USB output message - any thread can publish to this channel to send data over USB */
struct usb_output_message {
	struct command_message_t cmd_msg;  /* Command message to send over USB */
};

/* SET_ADC_USB_LOG command message */
struct set_adc_usb_log_message {
	bool enable;  /* Enable (true) or disable (false) ADC USB logging */
};

/* ENABLE_SERVO_CONTROLLER command message */
struct ENABLE_SERVO_CONTROLLER_message {
	bool enable;  /* Enable (true) or disable (false) servo controller */
};

/* JOINTS command message - sets all 18 servo angles in radians */
/* NUM_SERVO_CHANNELS is defined in servo_controller.h */
struct set_joints_message {
	float angles[NUM_SERVO_CHANNELS];  /* 18 servo angles in radians (0 = center) */
};

/* Servo update notification message - indicates which servos need updating */
struct servo_update_message {
	uint32_t servo_mask;  /* Bitmask: bit N set = servo N needs update (0-17) */
};

/* ZBUS channel declarations */
/* Channel definitions are in src/zbus_message.c */
ZBUS_CHAN_DECLARE(
	leds_chan,
	set_mode_chan,
	enable_leg_chan,
	set_leg_servo_offsets_chan,
	save_servo_settings_chan,
	voltage_request_chan,
	voltage_response_chan,
	current_request_chan,
	current_response_chan,
	get_leg_servo_settings_request_chan,
	get_leg_servo_settings_response_chan,
	set_adc_interval_chan,
	set_adc_average_count_chan,
	set_adc_usb_log_chan,
	ENABLE_SERVO_CONTROLLER_chan,
	set_joints_chan,
	servo_update_chan,
	adc_data_chan,
	usb_output_chan
);

#endif /* ZBUS_MESSAGE_H */

