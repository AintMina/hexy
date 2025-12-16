#include "config.h"
#include "usb_serial.h"
#include "mqtt_client.h"
#include "message_parser.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <stdbool.h>
#define _POSIX_C_SOURCE 200809L
#define _POSIX_C_SOURCE 200809L

static bool running = true;

static void signal_handler(int sig) {
    (void)sig;
    running = false;
}

/* Callback when message received from USB serial */
static void usb_message_received(const struct command_message_t *msg) {
    const char *topic;
    
    /* Determine topic based on command type */
    if (msg->command == LEGS_ADC) {
        topic = "servo2350/data/adc";
    } else if (msg->command == GET_IMU_DATA) {
        topic = "servo2350/data/imu";
    } else {
        topic = "servo2350/response";
    }
    
    /* Publish to MQTT */
    mqtt_client_publish(topic, msg);
}

/* Callback when message received from MQTT */
static void mqtt_message_received(const char *topic, const struct command_message_t *msg) {
    /* Forward to USB serial */
    usb_serial_send(msg);
}

int main(int argc, char *argv[]) {
    struct mqtt_config config;
    const char *config_file = "config/mqtt_config.txt";
    bool verbose = false;
    int ret;
    
    /* Parse command line arguments */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-v") == 0 || strcmp(argv[i], "--verbose") == 0) {
            verbose = true;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            fprintf(stderr, "Usage: %s [OPTIONS] [CONFIG_FILE]\n", argv[0]);
            fprintf(stderr, "Options:\n");
            fprintf(stderr, "  -v, --verbose    Enable verbose logging\n");
            fprintf(stderr, "  -h, --help       Show this help message\n");
            fprintf(stderr, "\n");
            fprintf(stderr, "If CONFIG_FILE is not specified, defaults to config/mqtt_config.txt\n");
            return 0;
        } else if (argv[i][0] != '-') {
            /* Not an option, treat as config file */
            config_file = argv[i];
        }
    }
    
    if (verbose) {
        fprintf(stderr, "[MAIN] Starting MQTT bridge...\n");
        fflush(stderr);
    }
    
    fprintf(stderr, "Loading configuration from %s...\n", config_file);
    fflush(stderr);
    
    /* Load configuration */
    ret = config_load(config_file, &config);
    if (ret != 0) {
        fprintf(stderr, "Error: Failed to load configuration\n");
        fflush(stderr);
        return 1;
    }
    
    if (verbose) {
        config_print(&config);
        fflush(stderr);
    }
    
    /* Setup signal handlers */
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);
    
    /* Initialize USB serial */
    fprintf(stderr, "Initializing USB serial on %s at %d baud...\n", config.serial_port, config.baud_rate);
    fflush(stderr);
    ret = usb_serial_init(config.serial_port, config.baud_rate, verbose);
    if (ret != 0) {
        fprintf(stderr, "Error: Failed to initialize USB serial\n");
        fflush(stderr);
        return 1;
    }
    fprintf(stderr, "USB serial initialized\n");
    fflush(stderr);
    
    /* Set USB message callback */
    usb_serial_set_callback(usb_message_received);
    
    /* Initialize MQTT client */
    fprintf(stderr, "Initializing MQTT client to %s:%d (client_id: %s)...\n", 
            config.broker_host, config.broker_port, config.client_id);
    fflush(stderr);
    ret = mqtt_client_init(config.broker_host, config.broker_port, config.client_id, verbose);
    if (ret != 0) {
        fprintf(stderr, "Error: Failed to initialize MQTT client\n");
        fflush(stderr);
        usb_serial_cleanup();
        return 1;
    }
    
    /* Set MQTT message callback */
    mqtt_client_set_message_callback(mqtt_message_received);
    
    /* Connect to MQTT broker */
    fprintf(stderr, "Connecting to MQTT broker...\n");
    fflush(stderr);
    ret = mqtt_client_connect();
    if (ret != 0) {
        fprintf(stderr, "Error: Failed to connect to MQTT broker\n");
        fflush(stderr);
        mqtt_client_cleanup();
        usb_serial_cleanup();
        return 1;
    }
    
    /* Wait for connection to be established (async callback) */
    /* Use shorter sleep intervals for faster connection detection */
    int wait_count = 0;
    int max_wait = 50; /* 50 * 0.1s = 5 seconds max */
    while (!mqtt_client_is_connected() && wait_count < max_wait) {
        sleep(0.1); /* 100ms instead of 1 second */
        wait_count++;
        if (verbose && (wait_count % 10 == 0)) {
            fprintf(stderr, "[MAIN] Waiting for connection... (%d/%d)\n", wait_count/10, max_wait/10);
            fflush(stderr);
        }
    }
    
    if (!mqtt_client_is_connected()) {
        fprintf(stderr, "Warning: Not connected after wait period! Subscriptions will happen in callback.\n");
        fflush(stderr);
    } else {
        fprintf(stderr, "Connected to MQTT broker\n");
        fflush(stderr);
        /* Subscribe manually if callback didn't do it (for paho-mqtt) */
        if (verbose) {
            fprintf(stderr, "[MAIN] Subscribing to command topics...\n");
            fflush(stderr);
        }
        mqtt_client_subscribe("servo2350/command/legs");
        mqtt_client_subscribe("servo2350/command/move");
        mqtt_client_subscribe("servo2350/command/joints");
        mqtt_client_subscribe("servo2350/command/control");
        mqtt_client_subscribe("servo2350/command/servo");
        mqtt_client_subscribe("servo2350/command/adc");
        mqtt_client_subscribe("servo2350/command/imu");
        mqtt_client_subscribe("servo2350/command/system");
        if (verbose) {
            fprintf(stderr, "[MAIN] All subscriptions complete\n");
            fflush(stderr);
        } else {
            fprintf(stderr, "Subscribed to command topics\n");
            fflush(stderr);
        }
    }
    
    /* Start receive threads */
    fprintf(stderr, "Starting receive threads...\n");
    fflush(stderr);
    usb_serial_start_receive_thread();
    mqtt_client_start_loop();
    
    fprintf(stderr, "MQTT bridge running. Press Ctrl+C to exit.\n");
    fflush(stderr);
    
    /* Main loop */
    while (running) {
        sleep(1);
        
        /* Check connection status and reconnect if needed */
        if (!mqtt_client_is_connected()) {
            if (verbose) {
                fprintf(stderr, "MQTT disconnected, attempting reconnect...\n");
                fflush(stderr);
            }
            mqtt_client_connect();
            if (mqtt_client_is_connected()) {
                /* Resubscribe */
                mqtt_client_subscribe("servo2350/command/legs");
                mqtt_client_subscribe("servo2350/command/move");
                mqtt_client_subscribe("servo2350/command/joints");
                mqtt_client_subscribe("servo2350/command/control");
                mqtt_client_subscribe("servo2350/command/servo");
                mqtt_client_subscribe("servo2350/command/adc");
                mqtt_client_subscribe("servo2350/command/imu");
                mqtt_client_subscribe("servo2350/command/system");
            }
        }
    }
    
    fprintf(stderr, "Shutting down...\n");
    
    /* Stop threads */
    usb_serial_stop_receive_thread();
    mqtt_client_stop_loop();
    
    /* Cleanup */
    mqtt_client_disconnect();
    mqtt_client_cleanup();
    usb_serial_cleanup();
    
    return 0;
}

