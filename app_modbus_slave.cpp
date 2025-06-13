#include "main.h"
#include "app_modbus_slave.h"
#include "mqtt.h"

#ifdef modbus_rtu

ModbusMaster beca;
#define SLAVE_ID 1

uint8_t power, fanSpeed, mode, lock, minu, hour, week, valve, fanControl, buttonLock, minSetTemp, maxSetTemp, deadZoneTemp, screenBright, becaFwVer;
float targetTemp, roomTemp;
int8_t becaTempOffset;
uint8_t becaFwVerType = BECA_FW_VER_000;

extern struct settings system_settings;

extern void sendModbusError(uint8_t);

void preTransmission()
{
  digitalWrite(MAX485_RE_NEG, 1);
  digitalWrite(MAX485_DE, 1);
}

void postTransmission()
{
  digitalWrite(MAX485_RE_NEG, 0);
  digitalWrite(MAX485_DE, 0);
}

void checkBecaFwVersion()
{
  uint8_t result = 0;  

  for(uint8_t i = 0; i < 2; i++)
  {
    result = beca.readHoldingRegisters(18, 1);
    if(result == beca.ku8MBSuccess)
    {
      becaFwVer = beca.getResponseBuffer(0x00);
      break;
    }
    else
    {
      Serial.println("Beca FW Ver Error");
    }
    result = 0;
    delay(500);
  }

  if(becaFwVer == 1)
  {
    becaFwVerType = BECA_FW_VER_006;
    Serial.println("Beca FW Version:006");
  }
  else
  {
    becaFwVerType = BECA_FW_VER_000;
    Serial.println("Beca FW Version:000");
  }
}

void init_modbusrtu(void)
{
  //Serial.println();
  //Serial.println("modbus rtu");

  beca.preTransmission(preTransmission);
  beca.postTransmission(postTransmission);

  Serial.print("Modbus-Serial:");
  Serial.print(system_settings.baud_rate);
  Serial.print(",");
  Serial.print(system_settings.parity);
  Serial.print(",");
  Serial.println(system_settings.slave_id);
  
  uint32_t c_parity = SERIAL_8N1;
  switch (system_settings.parity)
  {
  case 1:
    c_parity = SERIAL_8N1;
    break;
  case 2:
    c_parity = SERIAL_8N2;
    break;
  case 3:
    c_parity = SERIAL_8E1;
    break;
  case 4:
    c_parity = SERIAL_8E2;
    break;
  case 5:
    c_parity = SERIAL_8O1;
    break;
  case 6:
    c_parity = SERIAL_8O2;
    break;
  default:
    c_parity = SERIAL_8N1;
  }
    
  Serial1.begin(system_settings.baud_rate, c_parity, MODBUS_RTU_RX, MODBUS_RTU_TX);
  beca.begin(SLAVE_ID, Serial1);
  delay(500);
  checkBecaFwVersion();
}

uint8_t readBecaData(void)
{
  uint8_t result = 0;

  if(becaFwVerType == BECA_FW_VER_006)  result = beca.readHoldingRegisters(0, 16);
  else                                  result = beca.readHoldingRegisters(0, 10);

  if (result == beca.ku8MBSuccess)
  {
    power = beca.getResponseBuffer(0x00);
    Serial.print(F("Power:"));
    Serial.print(power);

    fanSpeed = beca.getResponseBuffer(0x01);
    Serial.print(F(",Fan:"));
    Serial.print(fanSpeed);

    mode = beca.getResponseBuffer(0x02);
    Serial.print(F(",Mode:"));
    Serial.print(mode);

    targetTemp = ((float)beca.getResponseBuffer(0x03)) / 10.0f;
    Serial.print(F(",Target:"));
    Serial.print(targetTemp);

    if(becaFwVerType == BECA_FW_VER_006)  roomTemp = ((float)beca.getResponseBuffer(0x0F)) / 10.0f;
    else                                  roomTemp = ((float)beca.getResponseBuffer(0x08)) / 10.0f;
    Serial.print(F(",Ambient:"));
    Serial.print(roomTemp);

    lock = beca.getResponseBuffer(0x04);
    Serial.print(F(",Lock:"));
    Serial.print(lock);

    if(becaFwVerType == BECA_FW_VER_006)  valve = beca.getResponseBuffer(0x10);
    else                                  valve = beca.getResponseBuffer(0x09);
    Serial.print(F(",Valve:"));
    Serial.print(valve);

    week = beca.getResponseBuffer(0x07);
    Serial.print(F(",Weekday:"));
    Serial.print(week);

    minu = beca.getResponseBuffer(0x05);
    hour = beca.getResponseBuffer(0x06);
    Serial.print(F(",Time:"));
    Serial.print(hour);
    Serial.print(':');
    Serial.println(minu);

    if(becaFwVerType == BECA_FW_VER_006)
    {
      becaTempOffset = (int8_t)beca.getResponseBuffer(PARA_TEMP_OFFSET);
      Serial.print(F("Temp-Offset:"));
      Serial.print(becaTempOffset);

      fanControl = beca.getResponseBuffer(PARA_FAN_CONTROL);
      Serial.print(F(",Fan-control:"));
      Serial.print(fanControl);

      buttonLock = beca.getResponseBuffer(PARA_BUTTON_LOCK);
      Serial.print(F(",Button-lcok:"));
      Serial.print(buttonLock);

      minSetTemp = beca.getResponseBuffer(PARA_MIN_SET_TEMP);
      Serial.print(F(",Min-set-temp:"));
      Serial.print(minSetTemp);

      maxSetTemp = beca.getResponseBuffer(PARA_MAX_SET_TEMP);
      Serial.print(F(",Max-set-temp:"));
      Serial.print(maxSetTemp);

      deadZoneTemp = beca.getResponseBuffer(PARA_DEAD_ZONE_TEMP);
      Serial.print(F(",Dead-zone-temp:"));
      Serial.print(deadZoneTemp);

      screenBright = beca.getResponseBuffer(PARA_SCREEN_BRIGHT);
      Serial.print(F(",Screen-bright:"));
      Serial.print(screenBright);
    }    
  }
  else
  {
    Serial.print(F("Error:"));
    Serial.println(result);
  }
  return result;
}

String getErrorType(uint8_t result)
{
  String message = "";

  if (result == beca.ku8MBIllegalFunction)
  {
    message = "Illegal function";
  }
  else if (result == beca.ku8MBIllegalDataAddress)
  {
    message = "Illegal data address";
  }
  else if (result == beca.ku8MBIllegalDataValue)
  {
    message = "Illegal data value";
  }
  else if (result == beca.ku8MBSlaveDeviceFailure)
  {
    message = "Slave device failure";
  }
  else if (result == beca.ku8MBInvalidSlaveID)
  {
    message = "Invalid slave ID";
  }
  else if (result == beca.ku8MBInvalidFunction)
  {
    message = "Invalid function";
  }
  else if (result == beca.ku8MBResponseTimedOut)
  {
    message = "Response timed out";
  }
  else if (result == beca.ku8MBInvalidCRC)
  {
    message = "Invalid CRC";
  }
  return message;
}

void writeBecaData(uint8_t para, uint16_t value)
{
  uint8_t result = 0;

  result = beca.writeSingleRegister(para, value);

  if(result == beca.ku8MBSuccess)
  {
    Serial.println("Modbus Write Success");
  }
  else
  {
    Serial.print("Modbus Write Error");
    sendModbusError(result);
  }
}
#endif