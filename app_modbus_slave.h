#ifndef APP_MODBUS_SLAVE_H
#define APP_MODBUS_SLAVE_H

#include "main.h"

#ifdef modbus_rtu

#include <ModbusMaster.h>

// Beca Firmware Version
#define BECA_FW_VER_000     0
#define BECA_FW_VER_006     1
#define BECA_FW_VER_002N    2

// Beca Thermostat Mode
#define BECA_MODE_COOLING   0
#define BECA_MODE_HEATING   1

// This is not Modbus Address, just macros to pass as argument
#define PARA_POWER          0
#define PARA_FAN_SPEED      1
#define PARA_MODE           2
#define PARA_LOCK           4
#define PARA_TARGET_TEMP    3
#define PARA_MIN            5
#define PARA_HOUR           6
#define PARA_WEEK           7
#define PARA_TEMP_OFFSET    8
#define PARA_FAN_CONTROL    9
#define PARA_BUTTON_LOCK    10
#define PARA_MIN_SET_TEMP   11
#define PARA_MAX_SET_TEMP   12
#define PARA_DEAD_ZONE_TEMP 13
#define PARA_SCREEN_BRIGHT  14

void init_modbusrtu(void);
uint8_t readBecaData(void);
String getErrorType(uint8_t );
void writeBecaData(uint8_t, uint16_t);

#endif
#endif