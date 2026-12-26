#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "dfu_update.h"

#include <errno.h>
#include <spawn.h>
#include <stdio.h>
#include <sys/wait.h>
#include <unistd.h>

#define FW_SETENV_PATH "/usr/sbin/fw_setenv"
#define REBOOT_PATH "/sbin/reboot"

extern char **environ;

int dfu_update_available(void)
{
    return geteuid() == 0 &&
           access(FW_SETENV_PATH, X_OK) == 0 &&
           access("/etc/fw_env.config", R_OK) == 0 &&
           access(REBOOT_PATH, X_OK) == 0;
}

static int run_tool(const char *path, char *const args[])
{
    pid_t child;
    int status;
    if (posix_spawn(&child, path, NULL, NULL, args, environ) != 0)
        return -1;

    pid_t waited;
    do {
        waited = waitpid(child, &status, 0);
    } while (waited < 0 && errno == EINTR);
    return waited == child && WIFEXITED(status) && WEXITSTATUS(status) == 0 ? 0 : -1;
}

int dfu_update_request_reboot(void)
{
    /* Same flag as the SDK dfu_update utility and SPI NOR U-Boot. */
    char *const mark[] = { "fw_setenv", "dfu_update_flag", "1", NULL };
    /* BusyBox init waits for the foreground UART menu to leave rcS. */
    char *const reboot[] = { "reboot", "-f", NULL };
    if (run_tool(FW_SETENV_PATH, mark) != 0)
        return -1;
    sync();
    if (run_tool(REBOOT_PATH, reboot) == 0)
        return 0;

    char *const clear[] = { "fw_setenv", "dfu_update_flag", "0", NULL };
    if (run_tool(FW_SETENV_PATH, clear) != 0)
        fprintf(stderr, "DFU reboot failed and dfu_update_flag could not be cleared\n");
    sync();
    return -1;
}
