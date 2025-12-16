#ifndef MESSAGE_PARSER_H
#define MESSAGE_PARSER_H

#include "command_message.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

bool message_parse_byte(uint8_t byte, struct command_message_t *msg, size_t *rx_index);
bool message_validate(const struct command_message_t *msg);
const char* command_to_topic(enum commands_e command);
enum commands_e topic_to_command(const char *topic);

#endif

