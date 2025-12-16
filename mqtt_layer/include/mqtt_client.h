#ifndef MQTT_CLIENT_H
#define MQTT_CLIENT_H

#include "command_message.h"
#include <stdbool.h>

typedef void (*mqtt_message_callback_t)(const char *topic, const struct command_message_t *msg);

int mqtt_client_init(const char *broker_host, int broker_port, const char *client_id, bool verbose);
void mqtt_client_cleanup(void);
int mqtt_client_connect(void);
void mqtt_client_disconnect(void);
int mqtt_client_publish(const char *topic, const struct command_message_t *msg);
int mqtt_client_subscribe(const char *topic);
void mqtt_client_set_message_callback(mqtt_message_callback_t callback);
void mqtt_client_start_loop(void);
void mqtt_client_stop_loop(void);
bool mqtt_client_is_connected(void);

#endif

