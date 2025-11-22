#ifndef COMMAND_HANDLER_H
#define COMMAND_HANDLER_H

#include "command_message.h"

/**
 * @brief Process a received command message
 * 
 * This function handles incoming command messages by parsing the command
 * type and executing the appropriate handler for each command.
 * 
 * @param msg Pointer to the received command message
 * @return 0 on success, negative error code on failure
 */
int command_handler_process(struct command_message_t *msg);

#endif /* COMMAND_HANDLER_H */

