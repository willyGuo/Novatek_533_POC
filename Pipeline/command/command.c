#include "command.h"

#include <string.h>

void command_reset(COMMAND_STATE *state)
{
	if (state != NULL)
		memset(state, 0, sizeof(*state));
}

int command_receive_lines(COMMAND_STATE *state, const unsigned char *data,
	size_t size, COMMAND_LINE_CB receive, void *context)
{
	if (!state || (!data && size) || !receive)
		return -1;

	for (size_t i = 0; i < size; ++i) {
		unsigned char ch = data[i];
		if (state->pending_cr && ch == '\n') {
			size_t length = state->length;
			int discard = state->discard;

			state->pending_cr = 0;
			state->length = 0;
			state->discard = 0;
			state->line[length] = '\0';
			if (!discard && receive(context, (const char *)state->line, length) != 0)
				return -1;
			continue;
		}

		if (state->pending_cr || ch == '\n' || ch == '\0')
			state->discard = 1;
		state->pending_cr = ch == '\r';
		if (state->pending_cr || state->discard)
			continue;

		if (state->length == COMMAND_LINE_MAX)
			state->discard = 1;
		else
			state->line[state->length++] = ch;
	}
	return 0;
}

typedef struct {
	COMMAND_SEND_CB send;
	void *context;
} ECHO_TARGET;

static int echo_line(void *context, const char *line, size_t length)
{
	ECHO_TARGET *target = context;
	unsigned char reply[COMMAND_LINE_MAX + sizeof(COMMAND_ECHO_PREFIX) + 1U];
	const size_t prefix_length = sizeof(COMMAND_ECHO_PREFIX) - 1U;

	memcpy(reply, COMMAND_ECHO_PREFIX, prefix_length);
	memcpy(reply + prefix_length, line, length);
	memcpy(reply + prefix_length + length, "\r\n", 2U);
	return target->send(target->context, reply, prefix_length + length + 2U);
}

int command_receive(COMMAND_STATE *state, const unsigned char *data,
	size_t size, COMMAND_SEND_CB send, void *context)
{
	ECHO_TARGET target = {send, context};

	if (!send)
		return -1;
	return command_receive_lines(state, data, size, echo_line, &target);
}
