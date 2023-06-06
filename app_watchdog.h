#ifndef APP_WATCHDOG_H
#define APP_WATCHDOG_H

void watchdog_init( void );

void watchdog_long_process_notify( bool ota);
void watchdog_reset( void );




#endif
