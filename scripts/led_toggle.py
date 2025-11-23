#!/usr/bin/env python3
"""
LED Toggle Test Script
Sends LED commands to toggle LED0 and LED1 via USB CDC ACM
"""

import serial
import struct
import time
import sys
from parse_header import get_message_constants

# Get constants from header file
_constants = get_message_constants()
PREFIX = _constants['PREFIX']
ID = _constants['ID']
LEDS_COMMAND = _constants['commands'].get('LEDS', 19)

def calculate_crc(prefix, length, id_val, command, data_bytes):
    """
    Calculate CRC for command message - matches C implementation exactly
    CRC is calculated over: prefix + length + id + command + data[0..length-1]
    This matches: (sizeof(struct) - sizeof(data) + length) - 1 bytes
    """
    # Sum: prefix + length + id + command + data[0..length-1]
    sum_bytes = prefix + length + id_val + command
    for byte in data_bytes[:length]:
        sum_bytes += byte
    
    # CRC = 0x100 - (sum & 0xff) - matches C code exactly
    crc = (0x100 - (sum_bytes & 0xFF)) & 0xFF
    return crc

def create_led_message(led_value):
    """
    Create a LED command message
    
    Args:
        led_value: uint8_t value where bit 0 = LED0, bit 1 = LED1
                  0x00 = both off
                  0x01 = LED0 on
                  0x02 = LED1 on
                  0x03 = both on
    
    Returns:
        bytes: Packed message ready to send
    """
    length = 1  # One byte of data
    data = [led_value]
    
    # Calculate CRC exactly like C code: prefix + length + id + command + data[0]
    crc = calculate_crc(PREFIX, length, ID, LEDS_COMMAND, data)
    
    # Build final message: prefix + length + id + command + data + crc
    # Note: CRC goes in data[length] position, matching C code: msg->data[msg->length] = msg->crc;
    message = struct.pack('B B B B B B',
                          PREFIX,
                          length,
                          ID,
                          LEDS_COMMAND,
                          data[0],
                          crc)
    
    return message

def main():
    # Configure serial port
    serial_port = '/dev/ttyACM0'  # Change to your actual serial port
    baud_rate = 115200
    timeout = 1
    
    try:
        with serial.Serial(serial_port, baud_rate, timeout=timeout) as ser:
            print(f"Connected to {serial_port}")
            print("LED0 Toggle Test - Press Ctrl+C to exit\n")
            
            # Toggle LED0 (bit 0) - same pattern as main.c for LED1
            led0_state = False
            
            try:
                while True:
                    # Toggle LED0 state
                    led0_state = not led0_state
                    led_value = 0x01 if led0_state else 0x00  # 0x01 = LED0 on, 0x00 = both off
                    
                    # Create and send LED command
                    message = create_led_message(led_value)
                    ser.write(message)
                    
                    state_name = "LED0 ON" if led0_state else "Both OFF"
                    print(f"Sent: {state_name} (value=0x{led_value:02X})")
                    print(f"  Message: {' '.join(f'{b:02X}' for b in message)}")
                    
                    # Verify message structure
                    unpacked = struct.unpack('B B B B B B', message)
                    print(f"  Prefix: 0x{unpacked[0]:02X}, Length: {unpacked[1]}, "
                          f"ID: 0x{unpacked[2]:02X}, Command: 0x{unpacked[3]:02X}, "
                          f"Data: 0x{unpacked[4]:02X}, CRC: 0x{unpacked[5]:02X}")
                    
                    # Verify CRC - match C implementation
                    calculated_crc = calculate_crc(unpacked[0], unpacked[1], unpacked[2], 
                                                  unpacked[3], [unpacked[4]])
                    if calculated_crc == unpacked[5]:
                        print("  CRC: Valid ✓")
                    else:
                        print(f"  CRC: Invalid! (calculated: 0x{calculated_crc:02X}, "
                              f"received: 0x{unpacked[5]:02X})")
                    
                    print()
                    time.sleep(0.5)  # Blink every 500ms (same as main.c)
                        
            except KeyboardInterrupt:
                print("\n\nExiting...")
                # Turn off both LEDs before exiting
                off_message = create_led_message(0x00)
                ser.write(off_message)
                print("Turned off both LEDs")
                
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
        print(f"Make sure {serial_port} exists and is not in use by another program")
        sys.exit(1)
    except FileNotFoundError:
        print(f"Serial port {serial_port} not found")
        sys.exit(1)

if __name__ == "__main__":
    main()
