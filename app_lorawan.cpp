#include "app_lorawan.h"
#include "main.h"
#include "SensorsReading.h"
#include <WiFi.h>
#include "MQTT.h"
#include <ModbusMaster.h>
#include "app_modbus_slave.h"

#ifdef lora_beelan
// OTAA para
uint8_t devEui[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
uint8_t appEui[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
uint8_t appKey[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

// ABP para
uint8_t nwkSKey[] = { 0x15, 0xb1, 0xd0, 0xef, 0xa4, 0x63, 0xdf, 0xbe, 0x3d, 0x11, 0x18, 0x1e, 0x1e, 0xc7, 0xda,0x85 };
uint8_t appSKey[] = { 0xd7, 0x2c, 0x78, 0x75, 0x8c, 0xdc, 0xca, 0xbf, 0x55, 0xee, 0x4a, 0x77, 0x8d, 0x16, 0xef,0x67 };
uint32_t devAddr =  ( uint32_t )0x007e6ae1;

// LoraWan channelsmask, default channels 0-7
uint16_t userChannelsMask[6]={ 0x00FF,0x0000,0x0000,0x0000,0x0000,0x0000 };

// LoraWan region, select in arduino IDE tools
LoRaMacRegion_t loraWanRegion = ACTIVE_REGION;

// LoraWan Class, Class A and Class C are supported
DeviceClass_t  loraWanClass = CLASS_C;

// the application data transmission duty cycle.  value in [ms].
uint32_t appTxDutyCycle = 15000;

// OTAA or ABP
bool overTheAirActivation = true;

// ADR enable
bool loraWanAdr = true;

// Indicates if the node is sending confirmed or unconfirmed messages 
bool isTxConfirmed = true;

// Application port 
uint8_t appPort = 2;
/*!
* Number of trials to transmit the frame, if the LoRaMAC layer did not
* receive an acknowledgment. The MAC performs a datarate adaptation,
* according to the LoRaWAN Specification V1.0.2, chapter 18.4, according
* to the following table:
*
* Transmission nb | Data Rate
* ----------------|-----------
* 1 (first)       | DR
* 2               | DR
* 3               | max(DR-1,0)
* 4               | max(DR-1,0)
* 5               | max(DR-2,0)
* 6               | max(DR-2,0)
* 7               | max(DR-3,0)
* 8               | max(DR-3,0)
*
* Note, that if NbTrials is set to 1 or 2, the MAC will not decrease
* the datarate, in case the LoRaMAC layer did not receive an acknowledgment
*/
uint8_t confirmedNbTrials = 5;

extern ModbusMaster beca;
extern uint16_t dataSendInterval;
extern uint8_t mqttLoraToggle;
extern uint8_t otaManual;
extern uint8_t deepSleepEnb;
extern uint16_t deepSleepTime;
extern char uLabel[15];
extern char otaUrl[50];
extern struct devices device_config;
extern struct reading sensors_reading;
extern struct settings system_settings;
extern uint8_t espResetCmd;
extern uint8_t otaUpdateCmd;
extern float bme_temp_offset;
extern int8_t bme_humd_offset;
extern int8_t thermostat_temp_offset;

#ifdef modbus_rtu
extern uint8_t power, fanSpeed, mode, lock, minu, hour, week, valve, fanControl, buttonLock, minSetTemp, maxSetTemp, deadZoneTemp, screenBright, becaFwVer;
extern float targetTemp, roomTemp;
extern int8_t becaTempOffset;
extern uint8_t becaFwVerType;
#endif

#ifdef ONE_WIRE_TEMP_SENSOR
extern float waterWinterThreshold;
extern float waterSummerThreshold;
#endif
extern uint32_t dataSendMs;
extern uint32_t uptime;

unsigned long previousMillis = 0; // will store last time message sent
int c = 0;
int boardType = 1;
char outStr[255];

void handleCommand(void);
void handleLoraRx(void);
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
extern void updateUnitLabel(char *);
#ifdef ONE_WIRE_TEMP_SENSOR
extern void updateWaterWinterThreshold(float );
extern void updateWaterSummerThreshold(float );
#endif

//downlink data handle function example
void downLinkDataHandle(McpsIndication_t *mcpsIndication)
{
  /*Serial.printf("+REV DATA:%s,RXSIZE %d,PORT %d\r\n",mcpsIndication->RxSlot?"RXWIN2":"RXWIN1",mcpsIndication->BufferSize,mcpsIndication->Port);
  Serial.print("+REV DATA:");
  for(uint8_t i=0;i<mcpsIndication->BufferSize;i++)
  {
    Serial.printf("%02X",mcpsIndication->Buffer[i]);
  }
  Serial.println();*/

  strncpy(outStr, (char*)mcpsIndication->Buffer, mcpsIndication->BufferSize);
  //Serial.println(outStr);
  handleLoraRx();
}

void handleLora()
{
  switch (deviceState)
  {
    case DEVICE_STATE_INIT:
    {
      Serial.println("Lora InIt");
      LoRaWAN.init(loraWanClass, loraWanRegion);
      break;
    }
    case DEVICE_STATE_JOIN:
    {
      Serial.println("Lora Join");
      LoRaWAN.join();
      break;
    }
    case DEVICE_STATE_SEND:
    {
      /*Serial.println("Lora Send");
      prepareTxFrame(appPort);
      LoRaWAN.send();*/
      deviceState = DEVICE_STATE_CYCLE;
      break;
    }
    case DEVICE_STATE_CYCLE:
    {        
        // Schedule next packet transmission
        ///txDutyCycleTime = appTxDutyCycle + randr(-APP_TX_DUTYCYCLE_RND, APP_TX_DUTYCYCLE_RND);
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
      LoRaWAN.cycle(10000);
      deviceState = DEVICE_STATE_SLEEP;
      break;
    }
    case DEVICE_STATE_SLEEP:
    {    
      LoRaWAN.sleep(loraWanClass);
      break;
    }
    default:
    {
      deviceState = DEVICE_STATE_INIT;
      break;
    }
  }
}

void sendLoraPacket(uint8_t packetNum)
{
#if defined waeev_board
  // double acc = sqrt(pow(sensors_reading.acc_x, 2) + pow(sensors_reading.acc_y, 2) + pow(sensors_reading.acc_z, 2));

  boardType = 1;
  Serial.print("lora Pkt:");
  Serial.println(packetNum);

  memset((char*)appData, '\0', sizeof((char*)appData));
  if (packetNum == 0)
  {    
    appDataSize = sprintf((char*)appData, "%d,%d,%d,%.1f,%d,%d,%d,%.1f,%d,%.1f,%d,%d",
            #ifdef modbus_rtu
            power,
            fanSpeed,
            mode,
            targetTemp,
            minSetTemp,
            maxSetTemp,
            deadZoneTemp,
            roomTemp,
            valve,
            #else
            0,0,0,0.0,0,0,0,0,0.0,0,
            #endif
            #ifdef ONE_WIRE_TEMP_SENSOR
            sensors_reading.oneWireTemperature,
            #else
            0,
            #endif
            packetNum,
            boardType);
    LoRaWAN.send();    
  }
  else if (packetNum == 1)
  {    
    appDataSize = sprintf((char*)appData, "%d,%d,%d,%d,%d,%d,%d,%d,%d",
    #ifdef modbus_rtu
    lock,
    minu,
    hour,
    week,
    fanSpeed,
    fanControl,
    buttonLock,
    #else
    0,0,0,0,0,0,0,
    #endif
    packetNum,
    boardType);
    LoRaWAN.send();
  }
  else if (packetNum == 2) //> sec_interval+interval)
  {    
    appDataSize = sprintf((char *)(char*)appData, "%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%d,%d,%d",
            sensors_reading.bosch_BME_iaq,
            sensors_reading.bosch_BME_Temprature,
            sensors_reading.bosch_BME_co2Equivalent,
            sensors_reading.bosch_BME_breathVocEquivalent,
            sensors_reading.bosch_BME_WQI,
            bme_temp_offset,
            bme_humd_offset,
            packetNum,
            boardType);
    LoRaWAN.send();
  }
  else if (packetNum == 3) //> sec_interval+interval)
  {    
    appDataSize = sprintf((char *)(char*)appData, "%.2f,%.2f,%.2f,%.2f,%d,%d,%d",
            sensors_reading.bosch_BME_Pressure,
            sensors_reading.bosch_BME_Humidity,
            sensors_reading.bosch_BME_iaqAccuracy,
            sensors_reading.bosch_BME_staticIaq,
            thermostat_temp_offset,
            packetNum,
            boardType);
    LoRaWAN.send();
  }
  else if (packetNum == 4)
  {    
    uptime = (uint32_t)(millis() / 1000.0);
    if (mqttLoraToggle != 1)
    {
      char ap_mac[20] = {0};
      char ssid[20] = {0};
      unsigned char *bssid = NULL;
      WiFi.SSID().toCharArray(ssid, 20);
      bssid = WiFi.BSSID();
      snprintf(ap_mac, 20, "%02X:%02X:%02X:%02X:%02X:%02X", bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);
      appDataSize = sprintf((char *)(char*)appData, "%d,%s,%d,%s,%s,%d,%d",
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
      appDataSize = sprintf((char *)(char*)appData, "%d,,,,,%d,%d", uptime, packetNum, boardType);
    }
    LoRaWAN.send();
  }
  else if (packetNum == 5)
  {    
    char thermostatType[5] = {0};
    #ifdef modbus_rtu
      if(becaFwVerType == BECA_FW_VER_006)
      {
        strcpy(thermostatType, "006");
      }
      else if(becaFwVerType == BECA_FW_VER_002U)
      {
        strcpy(thermostatType, "002U");
      }
      else
      {
        strcpy(thermostatType, "002");
      }
    #else
      strcpy(thermostatType, "---");
    #endif
    
    appDataSize = sprintf((char*)appData, "%d,%d,%d,%d,%d,%d,%s,%d,%.1f,%.1f,%d,%d",
            otaManual,
            dataSendInterval,
            mqttLoraToggle,
            deepSleepEnb,
            deepSleepTime,
            #ifdef modbus_rtu
              screenBright,
            #else
              0,
            #endif
            thermostatType,
            #ifdef ONE_WIRE_TEMP_SENSOR
            waterWinterThreshold,
            waterSummerThreshold,
            #else
              0.0,0.0,
            #endif
            packetNum,
            boardType);
    LoRaWAN.send();
  }
  else if (packetNum == 6)
  {    
    appDataSize = sprintf((char*)appData, "%s,%s,%s,%d,%s,%s,%s,%s,%d,%s,%d,%d",
            system_settings.mqtt_hostname,
            system_settings.username,
            system_settings.password,
            system_settings.mqtt_port,
            otaUrl,
            device_config.device_type,
            FIRMWARE_VERSION,
            HARDWARE_VERSION,
            #ifdef modbus_rtu
            becaFwVer,
            #else
            0,
            #endif
            uLabel,
            packetNum,
            boardType);
    LoRaWAN.send();
  }
  //////////////////////////////////////////////////////////////////////////////////
#elif defined(ahu_board)
  boardType = 1;
  if (c == 0)
  {
    Serial.print("lora Sending: ");
    memset((char*)appData, '\0', sizeof((char*)appData));
    appDataSize = snprintf((char*)appData, sizeof((char*)appData), "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d",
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
    LoRaWAN.send();
    c = 1;
  }
  ////////////////////////////////////////////////////
  else if (c == 1) //> sec_interval+interval)
  {
    Serial.println("lora Sending:2");
    memset((char*)appData, '\0', sizeof((char*)appData));
    // snprintf((char*)lora_data, sizeof(lora_data), "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d",sensors_reading.bosch_BME_iaq, sensors_reading.MICS_CO2, sensors_reading.MICS_VOC,sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,sensors_reading.FSP_Pressure);
    // snprintf((char*)lora_data, sizeof(lora_data), "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d",10.10, 11.11, 12.12,13.13, 14.14,15.15, 16.16,17);
    appDataSize = snprintf((char*)appData, sizeof((char*)appData), "%.2f,%.2f,%.2f,%d,%d,%d,%d,%d",
             sensors_reading.bosch_BME_Gas,
             sensors_reading.bosch_BME_co2Equivalent,
             sensors_reading.bosch_BME_breathVocEquivalent,
             sensors_reading.pm1,
             sensors_reading.pm25,
             sensors_reading.pm10,
             c,
             boardType);
    LoRaWAN.send();
    c = 0;
  }
#endif
  Serial.println((char*)appData);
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
    uint8_t validCmdRcvd = 0;
    bool need_save = false;
    Serial.print("lora rx:");
    Serial.println(outStr);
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
        Serial.print("Sleep Time:");
        Serial.println(tmp);
        validCmdRcvd = 5;
    }
    else if (outStr[0] == 'm' && outStr[4] == 'b') // mqttbroker:XXXXXXX
    {
        updateMqttBroker(&outStr[11]);
        Serial.print("MQTT Broker:");
        Serial.println(&outStr[11]);
        validCmdRcvd = 6;
    }
    else if (outStr[0] == 'm' && outStr[4] == 'p' && outStr[5] == 'o') // mqttport:1885
    {
        uint16_t tmp = atoi(&outStr[9]);
        updateMqttPort(tmp);
        Serial.print("MQTT Port:");
        Serial.println(tmp);
        validCmdRcvd = 6;
    }
    else if (outStr[0] == 'm' && outStr[4] == 'u') // mqttusername:XXXXX
    {
        updateMqttUsername(&outStr[13]);
        Serial.print("MQTT Username:");
        Serial.println(&outStr[13]);
        
        validCmdRcvd = 6;
    }
    else if (outStr[0] == 'm' && outStr[4] == 'p' && outStr[5] == 'a') // mqttpass:XXXX
    {
        updateMqttPass(&outStr[9]);
        Serial.print("MQTT Password:");
        Serial.println(&outStr[9]);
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
        Serial.print("Data Send Interval:");
        Serial.println(tmp);
        validCmdRcvd = 5;
    }
    else if (outStr[0] == 'm' && outStr[5] == 'l' && outStr[10] == 'a') // mqtt-lora-toggle:0
    {
        uint16_t tmp = atoi(&outStr[17]);
        updateMqttLoraToggle(tmp);
        Serial.print("MQTT/LORA Toggle:");
        Serial.println(tmp);
        validCmdRcvd = 5;
    }
    else if (outStr[0] == 'o' && outStr[3] == 'm' && outStr[8] == 'l') // otamanual:0
    {
        uint16_t tmp = atoi(&outStr[10]);
        updateOtaManual(tmp);
        Serial.print("OTA Manual:");
        Serial.println(tmp);
        validCmdRcvd = 5;
    }
    else if (outStr[0] == 'o' && outStr[3] == 'u' && outStr[5] == 'l') // otaurl:XXXX
    {
        updateOtaUrl(&outStr[7]);
        Serial.print("OTA URL:");
        Serial.println(&outStr[7]);
        validCmdRcvd = 6;
    }
    else if (outStr[0] == 't' && outStr[2] == 'o') // t_o:XXXX
    {
        float tmp = atof(&outStr[4]);
        updateTempOffset(tmp);
        Serial.print("Temp Offset:");
        Serial.println(tmp);
        validCmdRcvd = 2;
    }
    else if (outStr[0] == 'h' && outStr[2] == 'o') // h_o:XXXX
    {
        int8_t tmp = atoi(&outStr[4]);
        updateHumdOffset(tmp);
        Serial.print("Humidity Offset:");
        Serial.println(tmp);
        validCmdRcvd = 2;
    }    
    else if (outStr[0] == 'u' && outStr[2] == 'a') // ulabel:XXXX
    {
      updateUnitLabel(&outStr[7]);
      Serial.print("Unit Label:");
      Serial.println(&outStr[7]);
      validCmdRcvd = 6;
    }
    #ifdef ONE_WIRE_TEMP_SENSOR
    else if (outStr[0] == 'w' && outStr[2] == 'w') // w_wlt:XXXX
    {
      float tmp = atof(&outStr[6]);
      updateWaterWinterThreshold(tmp);
      Serial.print("Water Winter Threshold:");
      Serial.println(tmp);
      validCmdRcvd = 5;
    }
    else if (outStr[0] == 'w' && outStr[2] == 's') // w_sht:XXXX
    {
      float tmp = atof(&outStr[6]);
      updateWaterSummerThreshold(tmp);
      Serial.print("Water Summer Threshold:");
      Serial.println(tmp);
      validCmdRcvd = 5;
    }
    #endif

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

#endif