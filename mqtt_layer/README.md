# MQTT Bridge Layer

Bidirectional bridge between servo2350 USB CDC ACM serial and MQTT broker.

## Build

```bash
make
```

**Dependencies:** `libmosquitto-dev` or `libpaho-mqtt3c-dev`

## Install

```bash
sudo make install
```

Installs to `/opt/servo2350/mqtt_layer/` and sets up systemd services for mosquitto and mqtt_bridge.

## Config

Edit `config/mqtt_config.txt`:
```
broker_host=localhost
broker_port=1883
client_id=servo2350_bridge
serial_port=/dev/ttyACM0
baud_rate=115200
```

## Usage

```bash
./bin/mqtt_bridge [-v] [config_file]
```

## Topics

**Commands (subscribe):**
- `servo2350/command/legs` - LEG_*_XYZ
- `servo2350/command/move` - MOVE_*
- `servo2350/command/joints` - JOINTS_*
- `servo2350/command/control` - GAIT, VELOCITY, etc.
- `servo2350/command/servo` - SERVO_*
- `servo2350/command/adc` - ADC_*
- `servo2350/command/imu` - IMU_*
- `servo2350/command/system` - LEDS, REBOOT, etc.

**Responses (publish):**
- `servo2350/response` - Command responses
- `servo2350/data/adc` - ADC streaming
- `servo2350/data/imu` - IMU data

## Message Format

Binary: `[PREFIX(1)][LENGTH(1)][ID(1)][COMMAND(1)][DATA(n)][CRC(1)]`
- PREFIX: 0x69
- ID: 0x00
- CRC: 0x100 - (sum & 0xFF)

## Security

**Auth:** Set `allow_anonymous false` in mosquitto.conf, create password/ACL files, uncomment password_file/acl_file.

**TLS:** Uncomment TLS listener in mosquitto.conf, change port to 8883.

**Network:** Change `listener 1883 0.0.0.0` to specific IP.

## Services

```bash
sudo systemctl status mqtt_bridge.service mosquitto.service
sudo journalctl -u mqtt_bridge.service -f
```
