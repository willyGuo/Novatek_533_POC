#ifndef PIPELINE_COMMAND_H
#define PIPELINE_COMMAND_H

#include <stddef.h>

#define COMMAND_LINE_MAX 1024U

typedef struct {
	unsigned char line[COMMAND_LINE_MAX + 1U];
	size_t length;
	int pending_cr;
	int discard;
} COMMAND_STATE;

typedef int (*COMMAND_LINE_CB)(void *context, const char *line, size_t size);
/* Deliver only CRLF-terminated lines. Drop malformed or oversized lines through the next CRLF. */
int command_receive_lines(COMMAND_STATE *state, const unsigned char *data,
    size_t size, COMMAND_LINE_CB receive, void *context);

void command_reset(COMMAND_STATE *state);
#endif
