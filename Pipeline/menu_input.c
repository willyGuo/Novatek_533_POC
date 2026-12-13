#include "menu.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>

int menu_read_option(void)
{
	char buf[32];
	char *end;

	printf(">> ");
	if (!fgets(buf, sizeof(buf), stdin) || buf[0] == 'q' || buf[0] == 'Q')
		return -1;

	unsigned long value = strtoul(buf, &end, 0);
	if (end == buf) {
		if (buf[0] != '\n' && buf[0] != '\r')
			puts("Invalid option");
		return MENU_OPTION_REFRESH;
	}
	while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n')
		++end;
	if (*end || value > INT_MAX) {
		puts("Invalid option");
		return MENU_OPTION_REFRESH;
	}
	return (int)value;
}
