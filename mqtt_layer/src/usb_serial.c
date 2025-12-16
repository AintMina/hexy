#define _POSIX_C_SOURCE 200809L
#include "usb_serial.h"
#include "message_parser.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>

static int serial_fd = -1;
static usb_message_callback_t message_callback = NULL;
static pthread_t receive_thread;
static bool receive_thread_running = false;
static bool verbose = false;

static void* receive_thread_func(void *arg) {
    (void)arg;
    uint8_t byte;
    struct command_message_t msg;
    size_t rx_index = 0;
    ssize_t bytes_read;
    
    while (receive_thread_running && serial_fd >= 0) {
        bytes_read = read(serial_fd, &byte, 1);
        if (bytes_read == 1) {
            if (message_parse_byte(byte, &msg, &rx_index)) {
                if (verbose) {
                    fprintf(stderr, "[USB] Received message: command=%d, length=%d\n", msg.command, msg.length);
                    fflush(stderr);
                }
                if (message_callback != NULL) {
                    message_callback(&msg);
                }
            }
        } else if (bytes_read < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                fprintf(stderr, "[USB] Error reading from serial port: %s\n", strerror(errno));
                break;
            }
        }
    }
    
    return NULL;
}

int usb_serial_init(const char *port, int baud_rate, bool verbose_param) {
    verbose = verbose_param;
    struct termios tty;
    speed_t speed;
    
    serial_fd = open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (serial_fd < 0) {
        fprintf(stderr, "Error opening serial port %s: %s\n", port, strerror(errno));
        return -1;
    }
    
    if (tcgetattr(serial_fd, &tty) != 0) {
        fprintf(stderr, "Error getting serial port attributes: %s\n", strerror(errno));
        close(serial_fd);
        serial_fd = -1;
        return -1;
    }
    
    /* Convert baud rate to speed_t */
    switch (baud_rate) {
        case 9600: speed = B9600; break;
        case 19200: speed = B19200; break;
        case 38400: speed = B38400; break;
        case 57600: speed = B57600; break;
        case 115200: speed = B115200; break;
        case 230400: speed = B230400; break;
        case 460800: speed = B460800; break;
        case 921600: speed = B921600; break;
        default:
            if (verbose) {
                fprintf(stderr, "Unsupported baud rate: %d, using 115200\n", baud_rate);
            }
            speed = B115200;
            break;
    }
    
    /* Set baud rate */
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);
    
    /* 8N1 */
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
#ifdef CRTSCTS
    tty.c_cflag &= ~CRTSCTS;
#endif
    tty.c_cflag |= CREAD | CLOCAL;
    
    /* Disable canonical mode */
    tty.c_lflag &= ~ICANON;
    tty.c_lflag &= ~ECHO;
    tty.c_lflag &= ~ECHOE;
    tty.c_lflag &= ~ISIG;
    
    /* Disable software flow control */
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    
    /* Raw output */
    tty.c_oflag &= ~OPOST;
    
    /* Set read timeout */
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 10; /* 1 second timeout */
    
    if (tcsetattr(serial_fd, TCSANOW, &tty) != 0) {
        fprintf(stderr, "Error setting serial port attributes: %s\n", strerror(errno));
        close(serial_fd);
        serial_fd = -1;
        return -1;
    }
    
    if (verbose) {
        fprintf(stderr, "Serial port %s opened successfully at %d baud\n", port, baud_rate);
    }
    return 0;
}

void usb_serial_cleanup(void) {
    if (serial_fd >= 0) {
        close(serial_fd);
        serial_fd = -1;
    }
}

int usb_serial_send(const struct command_message_t *msg) {
    if (serial_fd < 0) {
        fprintf(stderr, "[USB] Serial port not initialized\n");
        return -1;
    }
    
    size_t msg_size = 4 + msg->length + 1; /* prefix + length + id + command + data + crc */
    if (verbose) {
        fprintf(stderr, "[USB] Sending message: command=%d, length=%d, size=%zu\n", msg->command, msg->length, msg_size);
        fflush(stderr);
    }
    
    /* Construct message in correct format: prefix + length + id + command + data[0..length-1] + data[length] (CRC) */
    uint8_t send_buffer[170]; /* Max message size */
    send_buffer[0] = msg->prefix;
    send_buffer[1] = msg->length;
    send_buffer[2] = msg->id;
    send_buffer[3] = msg->command;
    memcpy(&send_buffer[4], msg->data, msg->length);
    send_buffer[4 + msg->length] = msg->data[msg->length]; /* CRC is stored at data[length] */
    
    if (verbose) {
        fprintf(stderr, "[USB] Constructed message - data[0]=0x%02X, CRC at data[%d]=0x%02X\n", 
                send_buffer[4], msg->length, send_buffer[4 + msg->length]);
        fflush(stderr);
        
        /* Print bytes being sent for debugging */
        fprintf(stderr, "[USB] Bytes: ");
        for (size_t i = 0; i < msg_size && i < 10; i++) {
            fprintf(stderr, "0x%02X ", send_buffer[i]);
        }
        fprintf(stderr, "\n");
        fflush(stderr);
    }
    
    /* Write all bytes at once */
    ssize_t bytes_written = write(serial_fd, send_buffer, msg_size);
    if (bytes_written != (ssize_t)msg_size) {
        fprintf(stderr, "[USB] Error writing to serial port: %s (wrote %zd of %zu bytes)\n", strerror(errno), bytes_written, msg_size);
        return -1;
    }
    
    /* Flush the output to ensure all data is sent */
    tcdrain(serial_fd);
    
    if (verbose) {
        fprintf(stderr, "[USB] Message sent successfully\n");
        fflush(stderr);
    }
    return 0;
}

void usb_serial_set_callback(usb_message_callback_t callback) {
    message_callback = callback;
}

void usb_serial_start_receive_thread(void) {
    if (receive_thread_running) {
        return;
    }
    
    if (serial_fd < 0) {
        fprintf(stderr, "Cannot start receive thread: serial port not initialized\n");
        return;
    }
    
    receive_thread_running = true;
    if (pthread_create(&receive_thread, NULL, receive_thread_func, NULL) != 0) {
        fprintf(stderr, "Error creating receive thread: %s\n", strerror(errno));
        receive_thread_running = false;
    }
}

void usb_serial_stop_receive_thread(void) {
    if (!receive_thread_running) {
        return;
    }
    
    receive_thread_running = false;
    pthread_join(receive_thread, NULL);
}

