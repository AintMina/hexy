#!/bin/bash
# Test script for LED command via MQTT
# This script calculates the CRC and sends LED commands

# Function to calculate CRC
calculate_crc() {
    local prefix=$1
    local length=$2
    local id=$3
    local command=$4
    local data_byte=$5
    
    local sum=$((prefix + length + id + command + data_byte))
    local crc=$((0x100 - (sum & 0xFF)))
    printf "%02x" $((crc & 0xFF))
}

# LEDS command = 21 (0x15)
LEDS_CMD=0x15
PREFIX=0x69
ID=0x00

echo "Testing LED commands via MQTT..."
echo ""

# Create a temporary file for binary message
TMPFILE=$(mktemp)

# Function to send LED command
send_led_command() {
    local data=$1
    local data_name=$2
    
    echo "$data_name..."
    LENGTH=0x01
    CRC=$(calculate_crc $PREFIX $LENGTH $ID $LEDS_CMD $data)
    
    # Use Python to create binary message (most reliable)
    python3 -c "
import sys
prefix = $PREFIX
length = $LENGTH
id_val = $ID
cmd = $LEDS_CMD
data_val = $data
crc_val = 0x$CRC
msg = bytes([prefix, length, id_val, cmd, data_val, crc_val])
sys.stdout.buffer.write(msg)
" > "$TMPFILE"
    
    mosquitto_pub -h localhost -t servo2350/command/system -f "$TMPFILE"
    echo "Sent: prefix=0x$(printf "%02x" $PREFIX), length=$LENGTH, id=0x$(printf "%02x" $ID), command=0x$(printf "%02x" $LEDS_CMD), data=0x$(printf "%02x" $data), crc=0x$CRC"
    sleep 2
}

# Turn LED0 on (bitfield: 0x01)
send_led_command 0x01 "Turning LED0 on"

# Turn LED1 on (bitfield: 0x02)
send_led_command 0x02 "Turning LED1 on"

# Turn both LEDs on (bitfield: 0x03)
send_led_command 0x03 "Turning both LEDs on"

# Turn both LEDs off (bitfield: 0x00)
send_led_command 0x00 "Turning both LEDs off"

# Cleanup
rm -f "$TMPFILE"

echo ""
echo "LED test complete!"
