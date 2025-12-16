#define _POSIX_C_SOURCE 200809L
#include "mqtt_client.h"
#include "message_parser.h"
#include "command_message.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <stdbool.h>
#include <errno.h>

#ifdef USE_MOSQUITTO
#include <mosquitto.h>
#else
#include <MQTTClient.h>
#endif

#ifdef USE_MOSQUITTO
static struct mosquitto *mosq = NULL;
static char broker_host[256];
static int broker_port;
#else
static MQTTClient client = NULL;
static MQTTClient_connectOptions conn_opts = MQTTClient_connectOptions_initializer;
#endif

static mqtt_message_callback_t message_callback = NULL;
static pthread_t loop_thread;
static bool loop_thread_running = false;
static bool connected = false;
static bool verbose = false;

#ifdef USE_MOSQUITTO
static void on_connect(struct mosquitto *mosq, void *obj, int rc) {
    (void)mosq;
    (void)obj;
    if (rc == 0) {
        connected = true;
        if (verbose) {
            fprintf(stderr, "[MQTT] Connected successfully\n");
            fflush(stderr);
        }
        
        /* Subscribe to all topics now that we're connected */
        if (verbose) {
            fprintf(stderr, "[MQTT] Auto-subscribing to command topics...\n");
            fflush(stderr);
        }
        mosquitto_subscribe(mosq, NULL, "servo2350/command/legs", 0);
        mosquitto_subscribe(mosq, NULL, "servo2350/command/move", 0);
        mosquitto_subscribe(mosq, NULL, "servo2350/command/joints", 0);
        mosquitto_subscribe(mosq, NULL, "servo2350/command/control", 0);
        mosquitto_subscribe(mosq, NULL, "servo2350/command/servo", 0);
        mosquitto_subscribe(mosq, NULL, "servo2350/command/adc", 0);
        mosquitto_subscribe(mosq, NULL, "servo2350/command/imu", 0);
        mosquitto_subscribe(mosq, NULL, "servo2350/command/system", 0);
        if (verbose) {
            fprintf(stderr, "[MQTT] All topics subscribed\n");
            fflush(stderr);
        }
    } else {
        if (verbose) {
            fprintf(stderr, "[MQTT] Connection failed: %s\n", mosquitto_connack_string(rc));
        }
        fflush(stderr);
    }
}

static void on_disconnect(struct mosquitto *mosq, void *obj, int rc) {
    (void)mosq;
    (void)obj;
    connected = false;
    if (verbose) {
        fprintf(stderr, "MQTT disconnected: %d\n", rc);
    }
}

static void on_subscribe(struct mosquitto *mosq, void *obj, int mid, int qos_count, const int *granted_qos) {
    (void)mosq;
    (void)obj;
    (void)mid;
    (void)qos_count;
    (void)granted_qos;
    if (verbose) {
        fprintf(stderr, "[MQTT] Subscription confirmed (mid=%d)\n", mid);
    }
    fflush(stderr);
}

static void on_message(struct mosquitto *mosq, void *obj, const struct mosquitto_message *message) {
    (void)mosq;
    (void)obj;
    struct command_message_t msg;
    
    if (verbose) {
        fprintf(stderr, "[MQTT] Received message on topic '%s', payloadlen=%d\n", message->topic, message->payloadlen);
        fflush(stderr);
    }
    
    /* Print first few bytes for debugging */
    if (verbose && message->payloadlen > 0) {
        uint8_t *payload = (uint8_t *)message->payload;
        fprintf(stderr, "[MQTT] First bytes: ");
        for (int i = 0; i < message->payloadlen && i < 10; i++) {
            fprintf(stderr, "0x%02X ", payload[i]);
        }
        fprintf(stderr, "\n");
        fflush(stderr);
    }
    
    /* Minimum message size: prefix + length + id + command + crc = 5 bytes */
    if (message->payloadlen >= 5) {
        /* Copy at least the header to get the length field */
        memcpy(&msg, message->payload, 4);
        /* Calculate actual message size: 4 (header) + length + 1 (crc) */
        size_t msg_size = 4 + msg.length + 1;
        if (verbose) {
            fprintf(stderr, "[MQTT] Message header: prefix=0x%02X, length=%d, id=0x%02X, command=%d, expected_size=%zu\n",
                    msg.prefix, msg.length, msg.id, msg.command, msg_size);
            fflush(stderr);
        }
        
        if (message->payloadlen >= (int)msg_size) {
            /* Copy the complete message */
            memcpy(&msg, message->payload, msg_size);
            
            /* Debug: Print what we copied */
            if (verbose) {
                fprintf(stderr, "[MQTT] After copy - data[0]=0x%02X, data[length]=data[%d]=0x%02X (CRC)\n", 
                        msg.data[0], msg.length, msg.data[msg.length]);
                fflush(stderr);
            }
            
            if (message_validate(&msg)) {
                if (verbose) {
                    fprintf(stderr, "[MQTT] Message validated, forwarding to USB (command=%d)\n", msg.command);
                    fflush(stderr);
                }
                if (message_callback != NULL) {
                    message_callback(message->topic, &msg);
                } else {
                    if (verbose) {
                        fprintf(stderr, "[MQTT] WARNING: message_callback is NULL!\n");
                        fflush(stderr);
                    }
                }
            } else {
                if (verbose) {
                    uint8_t calc_crc = command_calculate_crc(&msg);
                    fprintf(stderr, "[MQTT] Message validation failed! CRC mismatch: received=0x%02X, calculated=0x%02X\n", 
                            msg.data[msg.length], calc_crc);
                    fflush(stderr);
                }
            }
        } else {
            if (verbose) {
                fprintf(stderr, "[MQTT] Message too short: got %d bytes, need %zu bytes\n", message->payloadlen, msg_size);
                fflush(stderr);
            }
        }
    } else {
        if (verbose) {
            fprintf(stderr, "[MQTT] Message too short: got %d bytes, need at least 5 bytes\n", message->payloadlen);
            fflush(stderr);
        }
    }
}

static void* loop_thread_func(void *arg) {
    (void)arg;
    while (loop_thread_running) {
        mosquitto_loop(mosq, 100, 1);
        sleep(1); /* 1s */
    }
    return NULL;
}
#else
static int on_message_arrived(void *context, char *topicName, int topicLen, MQTTClient_message *message) {
    (void)context;
    (void)topicLen;
    struct command_message_t msg;
    
    if (verbose) {
        fprintf(stderr, "[MQTT] Received message on topic '%s', payloadlen=%d\n", topicName, message->payloadlen);
        fflush(stderr);
    }
    
    /* Minimum message size: prefix + length + id + command + crc = 5 bytes */
    if (message->payloadlen >= 5) {
        /* Copy at least the header to get the length field */
        memcpy(&msg, message->payload, 4);
        /* Calculate actual message size: 4 (header) + length + 1 (crc) */
        size_t msg_size = 4 + msg.length + 1;
        if (verbose) {
            fprintf(stderr, "[MQTT] Message header: prefix=0x%02X, length=%d, id=0x%02X, command=%d, expected_size=%zu\n",
                    msg.prefix, msg.length, msg.id, msg.command, msg_size);
            fflush(stderr);
        }
        
        if (message->payloadlen >= (int)msg_size) {
            /* Copy the complete message */
            memcpy(&msg, message->payload, msg_size);
            
            /* Debug: Print what we copied */
            if (verbose) {
                fprintf(stderr, "[MQTT] After copy - data[0]=0x%02X, data[length]=data[%d]=0x%02X (CRC)\n", 
                        msg.data[0], msg.length, msg.data[msg.length]);
                fflush(stderr);
            }
            
            if (message_validate(&msg)) {
                if (verbose) {
                    fprintf(stderr, "[MQTT] Message validated, forwarding to USB (command=%d)\n", msg.command);
                    fflush(stderr);
                }
                if (message_callback != NULL) {
                    message_callback(topicName, &msg);
                } else {
                    if (verbose) {
                        fprintf(stderr, "[MQTT] WARNING: message_callback is NULL!\n");
                        fflush(stderr);
                    }
                }
            } else {
                if (verbose) {
                    uint8_t calc_crc = command_calculate_crc(&msg);
                    fprintf(stderr, "[MQTT] Message validation failed! CRC mismatch: received=0x%02X, calculated=0x%02X\n", 
                            msg.data[msg.length], calc_crc);
                    fflush(stderr);
                }
            }
        } else {
            if (verbose) {
                fprintf(stderr, "[MQTT] Message too short: got %d bytes, need %zu bytes\n", message->payloadlen, msg_size);
                fflush(stderr);
            }
        }
    } else {
        if (verbose) {
            fprintf(stderr, "[MQTT] Message too short: got %d bytes, need at least 5 bytes\n", message->payloadlen);
            fflush(stderr);
        }
    }
    
    MQTTClient_freeMessage(&message);
    MQTTClient_free(topicName);
    return 1;
}

static void on_connection_lost(void *context, char *cause) {
    (void)context;
    connected = false;
    if (verbose) {
        fprintf(stderr, "MQTT connection lost: %s\n", cause ? cause : "unknown");
    }
}

static void* loop_thread_func(void *arg) {
    (void)arg;
    while (loop_thread_running) {
        MQTTClient_yield();
        sleep(1); /* 1s */
    }
    return NULL;
}
#endif

int mqtt_client_init(const char *broker_host_param, int broker_port_param, const char *client_id, bool verbose_param) {
    verbose = verbose_param;
#ifdef USE_MOSQUITTO
    strncpy(broker_host, broker_host_param, sizeof(broker_host) - 1);
    broker_host[sizeof(broker_host) - 1] = '\0';
    broker_port = broker_port_param;
    
    mosquitto_lib_init();
    mosq = mosquitto_new(client_id, true, NULL);
    if (mosq == NULL) {
        fprintf(stderr, "Error creating MQTT client\n");
        return -1;
    }
    
    mosquitto_connect_callback_set(mosq, on_connect);
    mosquitto_disconnect_callback_set(mosq, on_disconnect);
    mosquitto_message_callback_set(mosq, on_message);
    mosquitto_subscribe_callback_set(mosq, on_subscribe);
#else
    char address[256];
    snprintf(address, sizeof(address), "tcp://%s:%d", broker_host_param, broker_port_param);
    
    int rc = MQTTClient_create(&client, address, client_id, MQTTCLIENT_PERSISTENCE_NONE, NULL);
    if (rc != MQTTCLIENT_SUCCESS) {
        fprintf(stderr, "Error creating MQTT client: %d\n", rc);
        return -1;
    }
    
    conn_opts.keepAliveInterval = 20;
    conn_opts.cleansession = 1;
    
    MQTTClient_setCallbacks(client, NULL, on_connection_lost, on_message_arrived, NULL);
#endif
    
    return 0;
}

void mqtt_client_cleanup(void) {
#ifdef USE_MOSQUITTO
    if (mosq) {
        mosquitto_disconnect(mosq);
        mosquitto_destroy(mosq);
        mosq = NULL;
    }
    mosquitto_lib_cleanup();
#else
    if (client) {
        MQTTClient_disconnect(client, 10000);
        MQTTClient_destroy(&client);
        client = NULL;
    }
#endif
}

int mqtt_client_connect(void) {
#ifdef USE_MOSQUITTO
    if (verbose) {
        fprintf(stderr, "[MQTT] Attempting to connect to %s:%d...\n", broker_host, broker_port);
        fflush(stderr);
    }
    int rc = mosquitto_connect(mosq, broker_host, broker_port, 60);
    if (rc != MOSQ_ERR_SUCCESS) {
        fprintf(stderr, "[MQTT] Error connecting to MQTT broker: %s\n", mosquitto_strerror(rc));
        fflush(stderr);
        return -1;
    }
    if (verbose) {
        fprintf(stderr, "[MQTT] Connect call returned success, waiting for callback...\n");
        fflush(stderr);
    }
    return 0;
#else
    int rc = MQTTClient_connect(client, &conn_opts);
    if (rc != MQTTCLIENT_SUCCESS) {
        fprintf(stderr, "Error connecting to MQTT broker: %d\n", rc);
        return -1;
    }
    connected = true;
    if (verbose) {
        fprintf(stderr, "[MQTT] Connected successfully\n");
    }
    return 0;
#endif
}

void mqtt_client_disconnect(void) {
#ifdef USE_MOSQUITTO
    if (mosq) {
        mosquitto_disconnect(mosq);
    }
#else
    if (client) {
        MQTTClient_disconnect(client, 10000);
    }
#endif
    connected = false;
}

int mqtt_client_publish(const char *topic, const struct command_message_t *msg) {
    if (!connected) {
        if (verbose) {
            fprintf(stderr, "[MQTT] Not connected, cannot publish\n");
        }
        return -1;
    }
    
    size_t msg_size = 4 + msg->length + 1; /* prefix + length + id + command + data + crc */
    if (verbose) {
        fprintf(stderr, "[MQTT] Publishing to topic '%s': command=%d, size=%zu\n", topic, msg->command, msg_size);
        fflush(stderr);
    }
    
#ifdef USE_MOSQUITTO
    int rc = mosquitto_publish(mosq, NULL, topic, msg_size, msg, 0, false);
    if (rc != MOSQ_ERR_SUCCESS) {
        fprintf(stderr, "[MQTT] Error publishing: %s\n", mosquitto_strerror(rc));
        return -1;
    }
    if (verbose) {
        fprintf(stderr, "[MQTT] Published successfully\n");
        fflush(stderr);
    }
    return 0;
#else
    MQTTClient_message pubmsg = MQTTClient_message_initializer;
    pubmsg.payload = (void*)msg;
    pubmsg.payloadlen = msg_size;
    pubmsg.qos = 0;
    pubmsg.retained = 0;
    
    MQTTClient_deliveryToken token;
    int rc = MQTTClient_publishMessage(client, topic, &pubmsg, &token);
    if (rc != MQTTCLIENT_SUCCESS) {
        fprintf(stderr, "[MQTT] Error publishing: %d\n", rc);
        return -1;
    }
    if (verbose) {
        fprintf(stderr, "[MQTT] Published successfully\n");
        fflush(stderr);
    }
    return 0;
#endif
}

int mqtt_client_subscribe(const char *topic) {
    if (!connected) {
        return -1;
    }
    
#ifdef USE_MOSQUITTO
    int rc = mosquitto_subscribe(mosq, NULL, topic, 0);
    if (rc != MOSQ_ERR_SUCCESS) {
        fprintf(stderr, "Error subscribing to MQTT topic %s: %s\n", topic, mosquitto_strerror(rc));
        return -1;
    }
    if (verbose) {
        fprintf(stderr, "[MQTT] Subscribed to %s\n", topic);
        fflush(stderr);
    }
    return 0;
#else
    int rc = MQTTClient_subscribe(client, topic, 0, NULL);
    if (rc != MQTTCLIENT_SUCCESS) {
        fprintf(stderr, "Error subscribing to MQTT topic %s: %d\n", topic, rc);
        return -1;
    }
    if (verbose) {
        fprintf(stderr, "[MQTT] Subscribed to %s\n", topic);
        fflush(stderr);
    }
    return 0;
#endif
}

void mqtt_client_set_message_callback(mqtt_message_callback_t callback) {
    message_callback = callback;
}

void mqtt_client_start_loop(void) {
    if (loop_thread_running) {
        return;
    }
    
    loop_thread_running = true;
    if (pthread_create(&loop_thread, NULL, loop_thread_func, NULL) != 0) {
        fprintf(stderr, "Error creating MQTT loop thread: %s\n", strerror(errno));
        loop_thread_running = false;
    }
}

void mqtt_client_stop_loop(void) {
    if (!loop_thread_running) {
        return;
    }
    
    loop_thread_running = false;
    pthread_join(loop_thread, NULL);
}

bool mqtt_client_is_connected(void) {
    return connected;
}

