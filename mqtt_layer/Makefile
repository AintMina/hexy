CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g
LDFLAGS = -lpthread

# Try to detect MQTT library (prefer mosquitto as it's more common)
HAS_MOSQUITTO := $(shell pkg-config --exists libmosquitto 2>/dev/null && echo yes || echo no)
HAS_PAHO := $(shell pkg-config --exists libpaho-mqtt3c 2>/dev/null && echo yes || echo no)

ifeq ($(HAS_MOSQUITTO),yes)
	CFLAGS += -DUSE_MOSQUITTO
	LDFLAGS += $(shell pkg-config --libs libmosquitto)
	CFLAGS += $(shell pkg-config --cflags libmosquitto)
	MQTT_LIB_NAME := mosquitto
else ifeq ($(HAS_PAHO),yes)
	LDFLAGS += $(shell pkg-config --libs libpaho-mqtt3c)
	CFLAGS += $(shell pkg-config --cflags libpaho-mqtt3c)
	MQTT_LIB_NAME := paho-mqtt
else
	# Fallback: try direct library linking (for systems without pkg-config)
	HAS_MOSQUITTO_DIRECT := $(shell ldconfig -p 2>/dev/null | grep -q libmosquitto && echo yes || echo no)
	ifeq ($(HAS_MOSQUITTO_DIRECT),yes)
		CFLAGS += -DUSE_MOSQUITTO
		LDFLAGS += -lmosquitto
		MQTT_LIB_NAME := mosquitto
	else
		$(error No MQTT library found! Please install either libmosquitto-dev or libpaho-mqtt3c-dev. See README.md for installation instructions.)
	endif
endif

SRCDIR = src
INCDIR = include
OBJDIR = build
BINDIR = bin
DESTDIR ?=

# Path to device include directory (relative to mqtt_layer)
DEVICE_INC = ../include

SOURCES = $(wildcard $(SRCDIR)/*.c)
OBJECTS = $(SOURCES:$(SRCDIR)/%.c=$(OBJDIR)/%.o)
TARGET = $(BINDIR)/mqtt_bridge

INCLUDES = -I$(INCDIR) -I$(DEVICE_INC)

.PHONY: all clean directories

all: directories $(TARGET)

directories:
	@mkdir -p $(OBJDIR)
	@mkdir -p $(BINDIR)

$(TARGET): $(OBJECTS)
	@echo "Linking with MQTT library: $(MQTT_LIB_NAME)"
	$(CC) $(OBJECTS) -o $@ $(LDFLAGS)
	@echo "Build complete: $(TARGET)"

$(OBJDIR)/%.o: $(SRCDIR)/%.c
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

clean:
	rm -rf $(OBJDIR) $(BINDIR)

install: $(TARGET)
	@echo "Installing systemd services..."
	@mkdir -p $(DESTDIR)/opt/servo2350/mqtt_layer/bin
	@mkdir -p $(DESTDIR)/opt/servo2350/mqtt_layer/config
	@mkdir -p $(DESTDIR)/etc/systemd/system
	@cp $(TARGET) $(DESTDIR)/opt/servo2350/mqtt_layer/bin/
	@cp config/mqtt_config.txt $(DESTDIR)/opt/servo2350/mqtt_layer/config/
	@cp mqtt_bridge.service $(DESTDIR)/etc/systemd/system/
	@cp mosquitto.conf $(DESTDIR)/opt/servo2350/mqtt_layer/
	@cp mosquitto.service $(DESTDIR)/etc/systemd/system/
	@chmod 755 $(DESTDIR)/opt/servo2350/mqtt_layer/bin/mqtt_bridge
	@chmod 644 $(DESTDIR)/opt/servo2350/mqtt_layer/config/mqtt_config.txt
	@chmod 644 $(DESTDIR)/opt/servo2350/mqtt_layer/mosquitto.conf
	@chmod 644 $(DESTDIR)/etc/systemd/system/mqtt_bridge.service
	@chmod 644 $(DESTDIR)/etc/systemd/system/mosquitto.service
	@echo "Creating mosquitto directories..."
	@sudo mkdir -p /var/lib/mosquitto /var/log/mosquitto || true
	@sudo chown mosquitto:mosquitto /var/lib/mosquitto /var/log/mosquitto 2>/dev/null || sudo chown root:root /var/lib/mosquitto /var/log/mosquitto || true
	@echo "Reloading systemd daemon..."
	@sudo systemctl daemon-reload || true
	@echo "Stopping default mosquitto service if running..."
	@sudo systemctl stop mosquitto.service 2>/dev/null || true
	@sudo systemctl disable mosquitto.service 2>/dev/null || true
	@echo "Enabling custom mosquitto.service..."
	@sudo systemctl enable mosquitto.service || true
	@echo "Enabling mqtt_bridge.service..."
	@sudo systemctl enable mqtt_bridge.service || true
	@echo "Starting mosquitto.service..."
	@sudo systemctl start mosquitto.service || true
	@sleep 1
	@echo "Starting mqtt_bridge.service..."
	@sudo systemctl start mqtt_bridge.service || true
	@echo "Installation complete!"
	@echo ""
	@echo "Service management:"
	@echo "  Mosquitto status: sudo systemctl status mosquitto.service"
	@echo "  MQTT bridge status: sudo systemctl status mqtt_bridge.service"
	@echo "  Mosquitto logs: sudo journalctl -u mosquitto.service -f"
	@echo "  MQTT bridge logs: sudo journalctl -u mqtt_bridge.service -f"
	@echo ""
	@echo "Note: Mosquitto is configured to listen on all interfaces (0.0.0.0:1883)"
	@echo "      To restrict access, edit /opt/servo2350/mqtt_layer/mosquitto.conf"

