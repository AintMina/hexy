#ifndef CONFIG_H
#define CONFIG_H

#define MAX_CONFIG_LINE 256
#define MAX_PATH_LEN 256

struct mqtt_config {
    char broker_host[256];
    int broker_port;
    char client_id[128];
    char serial_port[MAX_PATH_LEN];
    int baud_rate;
};

int config_load(const char *filename, struct mqtt_config *config);
void config_print(const struct mqtt_config *config);

#endif

