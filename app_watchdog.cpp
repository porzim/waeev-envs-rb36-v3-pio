#include "esp_system.h"
#include "Arduino.h"


bool watchdog_long_process = false;
const int wdtTimeout = 60000;  //time in ms to trigger the watchdog
hw_timer_t *timer = NULL;

void IRAM_ATTR resetModule ( void ) {
  if ( !watchdog_long_process ) { 
    printf("reboot\n");
    esp_restart();
  }
}

void watchdog_long_process_notify ( bool long_process ) {
    watchdog_long_process = long_process ; 
}


void watchdog_init( void ){

  //timer = timerBegin(0, 80, true);                  //timer 0, div 80
  timer = timerBegin(1000000);
  //timerAttachInterrupt(timer, &resetModule, true);  //attach callback
  timerAttachInterrupt(timer, &resetModule);
  //timerAlarmWrite(timer, wdtTimeout * 1000, false); //set time in us
  //timerAlarmEnable(timer);                          //enable interrupt
  timerAlarm(timer, (wdtTimeout * 1000), false, 0);
}

void watchdog_reset( void ){

      timerWrite(timer, 0); //reset timer (feed watchdog)

}
