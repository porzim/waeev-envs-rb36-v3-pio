#include "Arduino.h"
//#include "ModbusIP_ESP8266.h"
#include "ModbusRTU.h"
#include "modbus_update_function.h"
#include "SensorsReading.h"
#include "MQTT.h"
#include "main.h"

//extern ModbusIP mb;
#ifdef modbus_rtu
extern ModbusRTU mb_rtu;
#endif

extern struct settings system_settings;
extern struct reading sensors_reading;

void mb_update_registers(void)
{
  uint16_t *f;
  uint16_t temp;
 
}
