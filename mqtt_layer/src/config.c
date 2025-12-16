#include "config.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

static void trim_whitespace(char *str) {
    char *start = str;
    char *end;
    
    /* Skip leading whitespace */
    while (isspace((unsigned char)*start)) {
        start++;
    }
    
    if (*start == 0) {
        *str = 0;
        return;
    }
    
    /* Find end of string */
    end = start + strlen(start) - 1;
    while (end > start && isspace((unsigned char)*end)) {
        end--;
    }
    
    /* Write new null terminator */
    end[1] = '\0';
    
    /* Move trimmed string to start */
    memmove(str, start, end - start + 2);
}

int config_load(const char *filename, struct mqtt_config *config) {
    FILE *file;
    char line[MAX_CONFIG_LINE];
    char key[128], value[256];
    
    /* Set defaults */
    strcpy(config->broker_host, "localhost");
    config->broker_port = 1883;
    strcpy(config->client_id, "servo2350_bridge");
    strcpy(config->serial_port, "/dev/ttyACM0");
    config->baud_rate = 115200;
    
    file = fopen(filename, "r");
    if (file == NULL) {
        fprintf(stderr, "Warning: Could not open config file '%s', using defaults\n", filename);
        return 0; /* Not an error, just use defaults */
    }
    
    while (fgets(line, sizeof(line), file)) {
        /* Skip comments and empty lines */
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') {
            continue;
        }
        
        /* Parse key=value */
        if (sscanf(line, "%127[^=]=%255s", key, value) == 2) {
            trim_whitespace(key);
            trim_whitespace(value);
            
            if (strcmp(key, "broker_host") == 0) {
                strncpy(config->broker_host, value, sizeof(config->broker_host) - 1);
                config->broker_host[sizeof(config->broker_host) - 1] = '\0';
            } else if (strcmp(key, "broker_port") == 0) {
                config->broker_port = atoi(value);
            } else if (strcmp(key, "client_id") == 0) {
                strncpy(config->client_id, value, sizeof(config->client_id) - 1);
                config->client_id[sizeof(config->client_id) - 1] = '\0';
            } else if (strcmp(key, "serial_port") == 0) {
                strncpy(config->serial_port, value, sizeof(config->serial_port) - 1);
                config->serial_port[sizeof(config->serial_port) - 1] = '\0';
            } else if (strcmp(key, "baud_rate") == 0) {
                config->baud_rate = atoi(value);
            }
        }
    }
    
    fclose(file);
    return 0;
}

void config_print(const struct mqtt_config *config) {
    fprintf(stderr, "MQTT Config:\n");
    fprintf(stderr, "  Broker: %s:%d\n", config->broker_host, config->broker_port);
    fprintf(stderr, "  Client ID: %s\n", config->client_id);
    fprintf(stderr, "  Serial Port: %s\n", config->serial_port);
    fprintf(stderr, "  Baud Rate: %d\n", config->baud_rate);
}

