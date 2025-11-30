# Servo2350 Scripts Documentation

This directory contains Python scripts for interacting with the servo2350 board via USB CDC ACM serial communication.

## Prerequisites

- Python 3 with `pyserial`, `pandas`, `matplotlib`, and `numpy` installed
- Access to the servo2350 board via serial port (default: `/dev/ttyACM0`)

## Scripts Overview

### Data Logging Scripts

#### `log_adc.py` - ADC Channel Logger

Logs ADC readings from a single channel to a CSV file.

**Usage:**
```bash
python log_adc.py <channel> <prefix> [options]
```

**Arguments:**
- `channel`: ADC channel number (0-17)
- `prefix`: Output file prefix (filename: `<prefix>_<interval>_<avg>.csv`)

**Options:**
- `-o, --output FILE`: Override default output filename
- `-p, --port PORT`: Serial port path (default: `/dev/ttyACM0`)
- `-m, --mode MODE`: Set mode before logging (default: 1 = MODE_IDLE)
- `-i, --interval MS`: ADC reading interval in milliseconds (default: 10)
- `-a, --average COUNT`: ADC averaging count (default: 1)
- `--no-header`: Don't set mode automatically

**Example:**
```bash
python log_adc.py 0 test_channel -i 20 -a 5
# Creates: test_channel_20_5.csv
```

**Notes:**
- Automatically enables ADC USB logging
- Robot must be in an active mode (not SLEEP or IDLE)
- Press Ctrl+C to stop logging

---

#### `log_servo.py` - Servo Sweep Logger

Sweeps all servos and logs both commanded angles and feedback angles from ADC.

**Usage:**
```bash
python log_servo.py [options]
```

**Options:**
- `-p, --port PORT`: Serial port path (default: `/dev/ttyACM0`)
- `-s, --speed SPEED`: Sweep speed in steps per second (default: 10)
- `-r, --range MIN MAX`: Angle range in radians (default: -2.356 to 2.356)
- `-c, --cycles CYCLES`: Number of complete sweep cycles (default: 1)
- `-o, --output FILE`: Output CSV file (default: `servo_log_<timestamp>.csv`)
- `-i, --interval MS`: ADC reading interval in milliseconds (default: 10)
- `-a, --average COUNT`: ADC averaging count (default: 1)
- `-v, --verbose`: Show detailed information

**Example:**
```bash
python log_servo.py -s 5 -c 2 -i 20 -a 10
```

**Output CSV Format:**
- Columns: `sample_number`, `commanded_angle`, `feedback_angle_0`, ..., `feedback_angle_17`

---

### Data Visualization Scripts

#### `plot_adc.py` - ADC Data Visualizer

Plots ADC channel data from CSV file with dark mode theme.

**Usage:**
```bash
python plot_adc.py <csv_file> [options]
```

**Options:**
- `-s, --save FIGURE`: Save plot to file instead of displaying
- `-t, --title TITLE`: Custom plot title
- `-w, --width WIDTH`: Figure width in inches (default: 12)
- `--height HEIGHT`: Figure height in inches (default: 6)

**Example:**
```bash
python plot_adc.py test_channel_20_5.csv -s plot.png -t "ADC Channel 0"
```

**Features:**
- Displays timestamp accuracy statistics
- Shows sample rate, mean, std, min, max values
- Dark theme for better visibility

---

#### `plot_servo.py` - Servo Data Visualizer

Plots servo commanded and feedback angles from CSV file.

**Usage:**
```bash
python plot_servo.py <csv_file> [options]
```

**Options:**
- `-s, --save FIGURE`: Save plot to file instead of displaying
- `-t, --title TITLE`: Custom plot title
- `-w, --width WIDTH`: Figure width in inches (default: 14)
- `--height HEIGHT`: Figure height in inches (default: 8)
- `-c, --channels LIST`: Comma-separated list of channels to plot (0-17, default: all)
- `-e, --error`: Plot error (commanded - feedback) instead of angles
- `--no-commanded`: Don't plot commanded angle
- `--no-feedback`: Don't plot feedback angles

**Example:**
```bash
python plot_servo.py servo_log_20240101_120000.csv -c 0,1,2 -e
```

---

### Servo Control Scripts

#### `sweep_servos.py` - Servo Sweep

Sweeps all 18 servos from minimum to maximum angle and back.

**Usage:**
```bash
python sweep_servos.py [options]
```

**Options:**
- `-p, --port PORT`: Serial port path (default: `/dev/ttyACM0`)
- `-s, --speed SPEED`: Sweep speed in steps per second (default: 10)
- `-r, --range MIN MAX`: Angle range in radians (default: -2.356 to 2.356)
- `-c, --cycles CYCLES`: Number of complete sweep cycles (0 = infinite, default: 0)
- `-v, --verbose`: Show detailed information

**Example:**
```bash
python sweep_servos.py -s 5 -c 3 -r -1.57 1.57
```

**Notes:**
- Press Ctrl+C to stop (returns servos to center)
- Default range: -135° to +135° (-2.356 to 2.356 radians)

---

#### `servo_settings.py` - Servo Settings Management

Reads and writes servo angle offsets and configuration.

**Usage:**

**Read offsets:**
```bash
# Read all servo offsets
python servo_settings.py read

# Read single servo offset
python servo_settings.py read --servo 5

# Read leg offsets (3 servos)
python servo_settings.py read --leg 0
```

**Write offsets:**
```bash
# Set single servo offset
python servo_settings.py write --servo 5 --offset 0.1

# Set leg offsets (3 servos)
python servo_settings.py write --leg 0 --offsets 0.05 -0.02 0.1

# Set all 18 servo offsets
python servo_settings.py write --all 0.1 0.05 -0.02 0.0 0.1 0.05 -0.02 0.0 0.1 0.05 -0.02 0.0 0.1 0.05 -0.02 0.0 0.1 0.05 -0.02 0.0
```

**Save to flash:**
```bash
python servo_settings.py save
```

**Read configuration:**
```bash
python servo_settings.py read-config
```

**Set configuration:**
```bash
python servo_settings.py set-config --center 1500 --range 270
```

**Options:**
- `-p, --port PORT`: Serial port path (default: `/dev/ttyACM0`)
- `-v, --verbose`: Show detailed information

---

#### `servo_calibrate.py` - Servo Calibration

Calibrates ADC to angle conversion by sweeping servos and collecting data.

**Usage:**
```bash
python servo_calibrate.py [options]
```

**Options:**
- `-p, --port PORT`: Serial port path (default: `/dev/ttyACM0`)
- `-c, --channel CH`: Servo channel to calibrate (0-17, default: all)
- `-s, --speed SPEED`: Sweep speed in steps per second (default: 5)
- `-r, --range MIN MAX`: Angle range in radians (default: -2.356 to 2.356)
- `-i, --interval MS`: ADC reading interval in milliseconds (default: 10)
- `-a, --average COUNT`: ADC averaging count (default: 10)
- `--send`: Send calibration values to device
- `-v, --verbose`: Show detailed information

**Example:**
```bash
python servo_calibrate.py -c 0 -s 3 -a 20 --send
```

**Output:**
- Calculates `adc_zero` (ADC value at 0 radians) and `adc_scale` (ADC units per radian)
- Displays R² value for calibration quality
- Optionally sends calibration values to device

---

### ADC Configuration Scripts

#### `set_adc_interval.py` - Set ADC Reading Interval

Configures the ADC reading interval.

**Usage:**
```bash
python set_adc_interval.py <interval_ms>
```

**Arguments:**
- `interval_ms`: ADC reading interval in milliseconds (minimum 1ms)

**Example:**
```bash
python set_adc_interval.py 50
```

**Note:** Serial port is hardcoded to `/dev/ttyACM0` in this script.

---

#### `set_adc_average_count.py` - Set ADC Averaging

Configures the number of ADC samples to average per reading.

**Usage:**
```bash
python set_adc_average_count.py <count>
```

**Arguments:**
- `count`: Number of samples to average (1-255, default: 1 = no averaging)

**Example:**
```bash
python set_adc_average_count.py 10
```

**Note:** Serial port is hardcoded to `/dev/ttyACM0` in this script.

---

### Utility Scripts

#### `send_command.py` - Generic Command Sender

Sends any command with optional data to the servo2350 board.

**Usage:**
```bash
python send_command.py <command> [data...]
```

**Arguments:**
- `command`: Command name or number (e.g., `LEGS_ADC`, `SET_MODE`, `29`)
- `data`: Optional data bytes (decimal, hex `0xNN`, or binary `0bNNNN`)

**Options:**
- `-p, --port PORT`: Serial port path (default: `/dev/ttyACM0`)
- `-v, --verbose`: Show detailed message information

**Examples:**
```bash
# Enable ADC thread
python send_command.py LEGS_ADC 1

# Disable ADC thread
python send_command.py LEGS_ADC 0

# Set mode to IDLE
python send_command.py SET_MODE 1

# Set ADC interval to 50ms
python send_command.py SET_ADC_INTERVAL 50

# Set ADC average count to 10
python send_command.py SET_ADC_AVERAGE_COUNT 10

# Toggle LED0
python send_command.py LEDS 0x01

# Send command by number
python send_command.py 29 1  # SET_MODE with mode=1
```

---

## Common Workflows

### Logging and Plotting ADC Data

```bash
# 1. Log ADC channel 0 with 20ms interval and 5-sample averaging
python log_adc.py 0 test_run -i 20 -a 5

# 2. Plot the logged data
python plot_adc.py test_run_20_5.csv
```

### Servo Sweep and Analysis

```bash
# 1. Sweep servos and log commanded/feedback angles
python log_servo.py -s 5 -c 2 -i 20 -a 10 -o sweep_data.csv

# 2. Plot servo data (error analysis)
python plot_servo.py sweep_data.csv -e

# 3. Plot specific channels only
python plot_servo.py sweep_data.csv -c 0,1,2
```

### Servo Calibration

```bash
# 1. Calibrate a single servo channel
python servo_calibrate.py -c 0 -s 3 -a 20 --send

# 2. Save calibration to flash
python servo_settings.py save
```

### Servo Offset Adjustment

```bash
# 1. Read current offsets
python servo_settings.py read

# 2. Adjust single servo offset
python servo_settings.py write --servo 5 --offset 0.05

# 3. Save to flash
python servo_settings.py save
```

---

## Notes

- All scripts use serial communication at 115200 baud
- Default serial port is `/dev/ttyACM0` (Linux) - adjust for your system
- Most scripts automatically clean up (disable threads, return servos to center) on exit
- Use Ctrl+C to gracefully stop logging/sweeping scripts
- CSV files are created in the current working directory unless `-o/--output` is specified

