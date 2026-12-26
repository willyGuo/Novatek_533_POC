#ifndef MENU_H
#define MENU_H

#define MENU_OPTION_REFRESH (-2)

/* Returns -1 for quit or EOF and MENU_OPTION_REFRESH for no valid selection. */
int menu_read_option(void);
int menu_run(void);
void sensor_menu_run(void);

#endif
