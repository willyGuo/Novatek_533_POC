#ifndef CONFIG_FILE_H
#define CONFIG_FILE_H
#include <stddef.h>
#include <stdio.h>

FILE *config_file_stage(const char *target,char *temporary,size_t capacity);
int config_file_sync(FILE *stream);
/* Preserve target.bak, then atomically replace target from the same filesystem. */
int config_file_commit(const char *temporary,const char *target);
/* Under the target's writer lock, seed a missing target from an existing file.
 * Returns 1 when copied, 0 when unnecessary or no source exists, -1 on failure. */
int config_file_copy_if_missing(const char *source, const char *target);
#endif
