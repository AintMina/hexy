#include "zbus_message.h"
#include "command_message.h"

/* ZBUS channel definitions */
/* Note: leds_listener is defined in led.c and added at runtime */
ZBUS_CHAN_DEFINE(
	leds_chan,                                    /* Channel name */
	struct leds_message,                          /* Message type */
	NULL,                                         /* Validator */
	NULL,                                         /* User data */
	ZBUS_OBSERVERS_EMPTY,                         /* Observers - added at runtime */
	ZBUS_MSG_INIT(.led_id = 0, .led_value = false)  /* Initial message */
);

ZBUS_CHAN_DEFINE(
	enable_leg_chan,
	struct enable_leg_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(0, false)
);

ZBUS_CHAN_DEFINE(
	set_servo_offsets_chan,
	struct set_servo_offsets_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.servo_channel = 0, .offsets = {0}, .count = 0)
);

ZBUS_CHAN_DEFINE(
	save_servo_settings_chan,
	struct save_servo_settings_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.dummy = 0)
);

ZBUS_CHAN_DEFINE(
	voltage_request_chan,
	struct voltage_request_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.dummy = 0)
);

ZBUS_CHAN_DEFINE(
	voltage_response_chan,
	struct voltage_response_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(0.0f)
);

ZBUS_CHAN_DEFINE(
	current_request_chan,
	struct current_request_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.dummy = 0)
);

ZBUS_CHAN_DEFINE(
	current_response_chan,
	struct current_response_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(0.0f)
);

ZBUS_CHAN_DEFINE(
	get_servo_offsets_request_chan,
	struct get_servo_offsets_request_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.servo_channel = 0, .count = 0)
);

ZBUS_CHAN_DEFINE(
	get_servo_offsets_response_chan,
	struct get_servo_offsets_response_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.servo_channel = 0, .offsets = {0}, .count = 0)
);

ZBUS_CHAN_DEFINE(
	set_adc_interval_chan,
	struct set_adc_interval_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.interval_ms = 10)
);

ZBUS_CHAN_DEFINE(
	set_adc_average_count_chan,
	struct set_adc_average_count_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.count = 1)
);

ZBUS_CHAN_DEFINE(
	adc_data_chan,
	struct adc_data_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.timestamp_ms = 0)  /* Initialize timestamp to 0 */
);

ZBUS_CHAN_DEFINE(
	set_adc_usb_log_chan,
	struct set_adc_usb_log_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.enable = false)  /* Default: USB logging disabled to prevent spam */
);

ZBUS_CHAN_DEFINE(
	set_adc_angle_conversion_chan,
	struct set_adc_angle_conversion_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.enable = true)  /* Default: angle conversion enabled */
);

ZBUS_CHAN_DEFINE(
	ENABLE_SERVO_CONTROLLER_chan,
	struct ENABLE_SERVO_CONTROLLER_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.enable = false)
);

ZBUS_CHAN_DEFINE(
	set_joints_chan,
	struct set_joints_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.angles = {0})  /* Initialize all angles to 0 (center position) */
);

ZBUS_CHAN_DEFINE(
	servo_update_chan,
	struct servo_update_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.servo_mask = 0)  /* Initialize to no servos need update */
);

ZBUS_CHAN_DEFINE(
	kinematics_update_chan,
	struct kinematics_update_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.leg_mask = 0)  /* Initialize to no legs need IK calculation */
);

ZBUS_CHAN_DEFINE(
	usb_output_chan,
	struct usb_output_message,
	NULL,
	NULL,
	ZBUS_OBSERVERS_EMPTY,                         /* Observers */
	ZBUS_MSG_INIT(.cmd_msg = {.prefix = PREFIX, .length = 0, .id = ID, .command = COMMAND_ERROR, .data = {0}, .crc = 0})  /* Initial: valid but no-op message (COMMAND_ERROR with length 0) */
);

