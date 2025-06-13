/****************************************************************************************
 * FileName   :  wifi_manager_parameters.cpp
 * Author     : The-DIY-Life-co.
 * Created on : Aug 11, 2020
 * Description: the source file to use wifi_manager parameters with SPIFFS
 ****************************************************************************************/

/*************************************** includes ***************************************/

#include <Arduino.h>
#include "SensorsReading.h"
#include "lora_beelan.h"
#include "MQTT.h"
#include "fsparameter.h"
#include "main.h"
#include <WiFi.h>
#include <EEPROM.h>
#include <PubSubClient.h>
#include <ModbusMaster.h>
#include "firmware_update.h"
// #include <WiFi.h>

extern ModbusMaster beca;

extern struct reading sensors_reading;
extern uint addr;
extern PubSubClient mqttclient;

#ifdef C_LORA

extern struct settings system_settings;

// OTAA credentials
// const char devEui[30] = "0000000000000001";
// const char appEui[30] = "0000000000000001";
// const char appKey[40] = "00000000000000000000000000000001";
bool loraConnected = false;

int lora_attempt = 0;

int boardType = 1;

// const unsigned long interval = 60000; // 30 s interval to send message
unsigned long previousMillis = 0; // will store last time message sent

const unsigned long sec_interval = 20000; // 60 s interval to send message
unsigned long sec_previousMillis = 0;     // will store last time message sent
int c = 0;

char lora_data[90];

char outStr[100];
byte recvStatus = 0;

extern uint16_t dataSendInterval;
extern uint8_t mqttLoraToggle;
extern uint8_t otaManual;
extern uint8_t deepSleepEnb;
extern uint16_t deepSleepTime;
extern char otaUrl[50];
extern struct devices device_config;
extern uint8_t espResetCmd;
extern uint8_t otaUpdateCmd;
extern float bme_temp_offset;
extern int8_t bme_humd_offset;

extern uint8_t power, fanSpeed, mode, lock, minu, hour, week, valve, speed;

extern float targetTemp, roomTemp;
extern uint32_t dataSendMs;
extern uint32_t uptime;

const sRFM_pins RFM_pins = {
    .CS = 18,
    .RST = 14,
    .DIO0 = 26,
    .DIO1 = 35,
    .DIO2 = 34,
    .DIO5 = -1,
};

void handleCommand(void);
extern void updateDeepSleepMode(uint8_t);
extern void updateDeepSleepTime(uint16_t);
extern void updateMqttBroker(char *);
extern void updateMqttPort(uint32_t);
extern void updateMqttUsername(char *);
extern void updateMqttPass(char *);
extern void updateDataSendInt(uint16_t);
extern void updateMqttLoraToggle(uint8_t);
extern void updateOtaManual(uint8_t);
extern void updateOtaUrl(char *);
extern void updateTempOffset(float);
extern void updateHumdOffset(int8_t);

/*
 * function to intialize the lora
 */
void lora_init()
{
  /*
    strcpy(system_settings.devEui, LORA_DEVEUI);
    strcpy(system_settings.appEui, LORA_APPEUI);
    strcpy(system_settings.appKey, LORA_APPKEY);
    */

  if (!lora.init())
  {
    Serial.println("RFM95 not detected");
    delay(5000);
    return;
  }

  // Set LoRaWAN Class change CLASS_A or CLASS_C
#ifdef battery_op
  lora.setDeviceClass(CLASS_A);
  Serial.println("Device is set in CLASS_A");
#endif

#ifndef battery_op
  lora.setDeviceClass(CLASS_C);
  Serial.println("Device is set in CLASS_C");
#endif

  // Set Data Rate
  lora.setDataRate(5);

  // set channel to random
  lora.setChannel(MULTI);

  lora.setTxPower(30, PA_BOOST_PIN);

  // Put OTAA Key and DevAddress here
  lora.setDevEUI(system_settings.devEui);
  lora.setAppEUI(system_settings.appEui);
  lora.setAppKey(system_settings.appKey);

  // Join procedure

  bool isJoined = false;
  uint8_t loraJoinAttempt = 0;
  while (!isJoined && loraJoinAttempt < 2)
  {
    Serial.print("Joining attempt:");
    Serial.println(loraJoinAttempt);

    isJoined = lora.join();
    delay(10000);
    loraJoinAttempt++;
  }
  if (isJoined)
  {
    Serial.println("Joined to network");
    loraConnected = true;
  }
  else
  {
    Serial.println("Lora Join Fail");
    loraConnected = false;
  }
}

void lora_handle()
{
  if (loraConnected)
  {
    // Check interval overflow
    if (!deepSleepEnb && ((unsigned long)(millis() - previousMillis) > dataSendMs))
    {
      previousMillis = millis();
      sendLoraPacket(c);
      c++;
      if (c > 6)
      {
        c = 0;
      }
    }
    handleLoraRx();
  }
}

void sendLoraPacket(uint8_t packetNum)
{
#if defined waeev_board
  // double acc = sqrt(pow(sensors_reading.acc_x, 2) + pow(sensors_reading.acc_y, 2) + pow(sensors_reading.acc_z, 2));

  boardType = 1;
  if (packetNum == 0)
  {
    Serial.println("lora Sending pckt-1");
    memset(lora_data, '\0', sizeof(lora_data));
    sprintf(lora_data, "%d,%d,%d,%.1f,%.1f,%d,%d,%d",
            power,
            fanSpeed,
            mode,
            targetTemp,
            roomTemp,
            valve,
            packetNum,
            boardType);
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
  }
  else if (packetNum == 1)
  {
    Serial.println("lora Sending pckt-2:");
    memset(lora_data, '\0', sizeof(lora_data));
    sprintf(lora_data, "%d,%d,%d,%d,%d,%d", lock, minu, hour, week, packetNum, boardType);
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
  }
  else if (packetNum == 2) //> sec_interval+interval)
  {
    Serial.println("lora Sending pckt-3:");
    memset(lora_data, '\0', sizeof(lora_data));
    sprintf((char *)lora_data, "%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%d,%d,%d",
            sensors_reading.bosch_BME_iaq,
            sensors_reading.bosch_BME_Temprature,
            sensors_reading.bosch_BME_co2Equivalent,
            sensors_reading.bosch_BME_breathVocEquivalent,
            sensors_reading.bosch_BME_WQI,
            bme_temp_offset,
            bme_humd_offset,
            packetNum,
            boardType);
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
  }
  else if (packetNum == 3) //> sec_interval+interval)
  {
    Serial.println("lora Sending pckt-4:");
    memset(lora_data, 0, sizeof(lora_data));
    sprintf((char *)lora_data, "%.2f,%.2f,%.2f,%.2f,%d,%d",
            sensors_reading.bosch_BME_Pressure,
            sensors_reading.bosch_BME_Humidity,
            sensors_reading.bosch_BME_iaqAccuracy,
            sensors_reading.bosch_BME_staticIaq,
            packetNum,
            boardType);
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
  }
  else if (packetNum == 4)
  {
    Serial.println("lora send pckt-5");
    memset(lora_data, 0, sizeof(lora_data));
    uptime = (uint32_t)(millis() / 1000.0);
    if (mqttLoraToggle != 1)
    {
      char ap_mac[20] = {0};
      char ssid[20] = {0};
      unsigned char *bssid = NULL;
      WiFi.SSID().toCharArray(ssid, 20);
      bssid = WiFi.BSSID();
      snprintf(ap_mac, 20, "%02X:%02X:%02X:%02X:%02X:%02X", bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);
      sprintf((char *)lora_data, "%d,%s,%d,%s,%s,%d,%d",
              uptime,
              ssid,
              WiFi.RSSI(),
              ap_mac,
              WiFi.localIP().toString().c_str(),
              packetNum,
              boardType);
    }
    else
    {
      sprintf((char *)lora_data, "%d,,,,,%d,%d", uptime, packetNum, boardType);
    }
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
  }
  else if (packetNum == 5)
  {
    Serial.println("lora send pckt-6");
    memset(lora_data, 0, sizeof(lora_data));
    sprintf((char *)lora_data, "%d,%d,%d,%d,%d,%d,%d",
            otaManual,
            dataSendInterval,
            mqttLoraToggle,
            deepSleepEnb,
            deepSleepTime,
            packetNum,
            boardType);
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
  }
  else if (packetNum == 6)
  {
    Serial.println("lora send pckt-7");
    memset(lora_data, 0, sizeof(lora_data));
    sprintf((char *)lora_data, "%s,%s,%s,%d,%s,%s,%s,%d,%d",
            system_settings.mqtt_hostname,
            system_settings.username,
            system_settings.password,
            system_settings.mqtt_port,
            otaUrl,
            device_config.device_type,
            FIRMWARE_VERSION,
            packetNum,
            boardType);
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
  }
  //////////////////////////////////////////////////////////////////////////////////
#elif defined(ahu_board)
  boardType = 1;
  if (c == 0)
  {
    Serial.print("lora Sending: ");
    snprintf((char *)lora_data, sizeof(lora_data), "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d",
             sensors_reading.bosch_BME_iaq,
             sensors_reading.MICS_CO2,
             sensors_reading.MICS_VOC,
             sensors_reading.bosch_BME_Temprature,
             sensors_reading.bosch_BME_Pressure,
             sensors_reading.bosch_BME_Humidity,
             sensors_reading.FSP_Pressure,
             c,
             boardType);
    // snprintf((char*)mydata, sizeof(mydata), "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d",10.10, 11.11, 12.12,13.13, 14.14,15.15, 16.16,17);
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
    c = 1;
  }
  ////////////////////////////////////////////////////
  else if (c == 1) //> sec_interval+interval)
  {
    Serial.println("lora Sending:2");
    memset(lora_data, 0, sizeof(lora_data));
    // snprintf((char*)lora_data, sizeof(lora_data), "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d",sensors_reading.bosch_BME_iaq, sensors_reading.MICS_CO2, sensors_reading.MICS_VOC,sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,sensors_reading.FSP_Pressure);
    // snprintf((char*)lora_data, sizeof(lora_data), "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d",10.10, 11.11, 12.12,13.13, 14.14,15.15, 16.16,17);
    snprintf((char *)lora_data, sizeof(lora_data), "%.2f,%.2f,%.2f,%d,%d,%d,%d,%d",
             sensors_reading.bosch_BME_Gas,
             sensors_reading.bosch_BME_co2Equivalent,
             sensors_reading.bosch_BME_breathVocEquivalent,
             sensors_reading.pm1,
             sensors_reading.pm25,
             sensors_reading.pm10,
             c,
             boardType);
    lora.sendUplink(lora_data, strlen(lora_data), 0, 1);
    c = 0;
  }
#endif
  Serial.println(lora_data);
}

void handleCommand(void)
{
  uint8_t result = 0;
  Serial.println("Command Received");

  switch (outStr[3])
  {
  case 'p':
    result = beca.writeSingleRegister(0, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Power updated");
    }
    else
    {
      Serial.print("Power update failed");
    }
    break;
  case 'f':
    result = beca.writeSingleRegister(1, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Fan updated");
    }
    else
    {
      Serial.print("Fan update failed");
    }
    break;
  case 'm':
    result = beca.writeSingleRegister(2, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Mode updated");
    }
    else
    {
      Serial.print("Mode update failed");
    }
    break;
  case 'l':
    result = beca.writeSingleRegister(4, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Lock updated");
    }
    else
    {
      Serial.print("Lock update failed");
    }
    break;
  case 'n':
    result = beca.writeSingleRegister(5, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Min updated");
    }
    else
    {
      Serial.print("Min update failed");
    }
    break;
  case 'h':
    result = beca.writeSingleRegister(6, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Hour updated");
    }
    else
    {
      Serial.print("Hour update failed");
    }
    break;
  case 'w':
    result = beca.writeSingleRegister(7, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Week updated");
    }
    else
    {
      Serial.print("Week update failed");
    }
    break;
  case 'v':
    result = beca.writeSingleRegister(9, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Valve updated");
    }
    else
    {
      Serial.print("Valve update failed");
    }
    break;
  case 't':
    result = beca.writeSingleRegister(3, atoi(&outStr[5]));
    if (result == beca.ku8MBSuccess)
    {
      Serial.println("Target updated");
    }
    else
    {
      Serial.print("Target update failed");
    }
    break;

  default:
    break;
  }
}

void handleLoraRx(void)
{
  recvStatus = lora.readData(outStr);
  if (recvStatus)
  {
    uint8_t validCmdRcvd = 0;
    bool need_save = false;
    Serial.println("lora rx:" + String(outStr));
    if ((int)outStr[0] == 1) // fan command
    {
#ifdef fan_drive
      // #ifdef ahu_board
      if ((int)outStr[1] == 1) // start
      {
        digitalWrite(relay_pin, HIGH);
      }
      else if ((int)outStr[1] == 0)
      {
        digitalWrite(relay_pin, LOW);
      }
      // #endif
#endif
    }
    else if ((int)outStr[0] == 2) // pm command
    {
#ifdef PM
      // #ifdef ahu_board
      if ((int)outStr[1] == 1) // start
      {
        digitalWrite(sleepPin, HIGH); // puts unit active (HIGH), sleep (LOW)
        Serial.println("done");
      }
      else if ((int)outStr[1] == 0)
      {
        digitalWrite(sleepPin, LOW); // puts unit active (HIGH), sleep (LOW)
      }
// #endif
#endif
    }
    else if ((int)outStr[0] == 3) // mqtt hostname command
    {
      strcpy(system_settings.mqtt_hostname, outStr + 1);
      need_save = true;
    }
    else if ((int)outStr[0] == 4) // mqtt port command
    {
      system_settings.mqtt_port = (uint16_t)atoi(outStr + 1);
      Serial.println(system_settings.mqtt_port);
      need_save = true;
    }
    else if ((int)outStr[0] == 5) // mqtt user name command
    {
      strcpy(system_settings.username, outStr + 1);
      need_save = true;
    }
    else if ((int)outStr[0] == 6) // mqtt user pw command
    {
      strcpy(system_settings.password, outStr + 1);
      need_save = true;
    }
    else if (outStr[0] == 'b' && outStr[1] == 'e') // be_X:value
    {
      handleCommand();
    }
    else if (outStr[0] == 's' && outStr[5] == 'e') // sleepen:1
    {
      if (outStr[8] == '1')
      {
        Serial.println("Sleep Enable");
        updateDeepSleepMode(1);
      }
      else if (outStr[8] == '0')
      {
        Serial.println("Sleep Disable");
        updateDeepSleepMode(0);
      }

      validCmdRcvd = 5;
      espResetCmd = 1;
    }
    else if (outStr[0] == 's' && outStr[5] == 't') // sleeptm:5
    {
      uint16_t tmp = atoi(&outStr[8]);
      updateDeepSleepTime(tmp);
      Serial.println("Sleep Time:" + String(tmp));
      validCmdRcvd = 5;
    }
    else if (outStr[0] == 'm' && outStr[4] == 'b') // mqttbroker:XXXXXXX
    {
      updateMqttBroker(&outStr[11]);
      Serial.println("MQTT Broker:" + String(&outStr[11]));
      validCmdRcvd = 6;
    }
    else if (outStr[0] == 'm' && outStr[4] == 'p' && outStr[5] == 'o') // mqttport:1885
    {
      uint16_t tmp = atoi(&outStr[9]);
      updateMqttPort(tmp);
      Serial.println("MQTT Port:" + String(tmp));
      validCmdRcvd = 6;
    }
    else if (outStr[0] == 'm' && outStr[4] == 'u') // mqttusername:XXXXX
    {
      updateMqttUsername(&outStr[13]);
      Serial.println("MQTT Username:" + String(&outStr[13]));
      validCmdRcvd = 6;
    }
    else if (outStr[0] == 'm' && outStr[4] == 'p' && outStr[5] == 'a') // mqttpass:XXXX
    {
      updateMqttPass(&outStr[9]);
      Serial.println("MQTT Password:" + String(&outStr[9]));
      validCmdRcvd = 6;
    }
    else if (outStr[0] == 'r' && outStr[4] == 't') // reset
    {
      espResetCmd = 1;
    }
    else if (outStr[0] == 'o' && outStr[3] == 's') // otastart
    {
      Serial.println("OTA Command received");
      otaUpdateCmd = 1;
    }
    else if (outStr[0] == 'd' && outStr[4] == 's' && outStr[8] == 'i') // datasendinterval:30
    {
      uint16_t tmp = atoi(&outStr[17]);
      updateDataSendInt(tmp);
      Serial.println("Data Send Interval:" + String(tmp));
      validCmdRcvd = 5;
    }
    else if (outStr[0] == 'm' && outStr[5] == 'l' && outStr[10] == 'a') // mqtt-lora-toggle:0
    {
      uint16_t tmp = atoi(&outStr[17]);
      updateMqttLoraToggle(tmp);
      Serial.println("MQTT/LORA Toggle:" + String(tmp));
      validCmdRcvd = 5;
    }
    else if (outStr[0] == 'o' && outStr[3] == 'm' && outStr[8] == 'l') // otamanual:0
    {
      uint16_t tmp = atoi(&outStr[10]);
      updateOtaManual(tmp);
      Serial.println("OTA Manual:" + String(tmp));
      validCmdRcvd = 5;
    }
    else if (outStr[0] == 'o' && outStr[3] == 'u' && outStr[5] == 'l') // otaurl:XXXX
    {
      updateOtaUrl(&outStr[7]);
      Serial.println("OTA URL:" + String(&outStr[7]));
      validCmdRcvd = 6;
    }
    else if (outStr[0] == 't' && outStr[2] == 'o') // t_o:XXXX
    {
      float tmp = atof(&outStr[4]);
      updateTempOffset(tmp);
      Serial.println("Temp Offset:" + String(tmp));
      validCmdRcvd = 2;
    }
    else if (outStr[0] == 'h' && outStr[2] == 'o') // h_o:XXXX
    {
      int8_t tmp = atoi(&outStr[4]);
      updateHumdOffset(tmp);
      Serial.println("Humidity Offset:" + String(tmp));
      validCmdRcvd = 2;
    }

    if (validCmdRcvd)
    {
      if (validCmdRcvd == 0)
      {
        sendLoraPacket(0);
      }
      else if (validCmdRcvd == 2)
      {
        sendLoraPacket(2);
      }
      else if (validCmdRcvd == 5)
      {
        sendLoraPacket(5);
      }
      else if (validCmdRcvd == 6)
      {
        sendLoraPacket(6);
      }

      if (mqttLoraToggle != 1)
      {
        MQTT_Periodic_status();
      }
    }
  }

  // Check Lora RX
  lora.update();
}

#endif
