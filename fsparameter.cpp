#include <WiFi.h>
#include <FS.h>
#include "SPIFFS.h"
#include <string.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <Arduino.h>
#include "main.h"

#include <FS.h>
#include "SPIFFS.h"
#include <EEPROM.h>
#include "MQTT.h"

const char device_config_file[] = "device_config.json";
extern struct settings system_settings;
extern uint8_t deepSleepEnb;
extern uint16_t deepSleepTime;
extern uint8_t loraPcktSleepCnt;
extern uint16_t dataSendInterval;
extern uint8_t mqttLoraToggle;
extern uint8_t otaManual;
extern char otaUrl[50];
extern float bme_temp_offset;
extern int8_t bme_humd_offset;
extern char uLabel[15];

#ifdef ONE_WIRE_TEMP_SENSOR
extern float waterWinterThreshold;
extern float waterSummerThreshold;
#endif

uint addr = 109;
uint addr_dt_e = 1; // MQTT_HOSTNAME_LENGTH + MQTT_USERNAME_LENGTH + MQTT_PASSWORD_LENGTH + MQTT_SUB_TOPIC_LENGTH + MQTT_STATUS_TOPIC_LENGTH + ON_MESSAGE_LENGTH + OFF_MESSAGE_LENGTH + MQTT_PWM_MAX_LENGTH + 2;

extern struct devices device_config;

void writeFSParameters(void)
{
  //struct settings temp = {0};

  // save the custom parameters to FS
  // if (shouldSaveConfig) {
  Serial.println("saving config To JSON");
  JsonDocument doc;
  JsonObject json = doc.to<JsonObject>();

  // start eeprom, and get the data from it in settings struct
  //   EEPROM.begin(512);

  //EEPROM.get(addr, temp);

  File configFile = SPIFFS.open("/config.json", "w");
  if (!configFile)
  {
    Serial.println("failed to open config file for writing");
    memset(system_settings.mqtt_hostname, '\0', sizeof(system_settings.mqtt_hostname));
    memset(system_settings.username, '\0', sizeof(system_settings.username));
    memset(system_settings.password, '\0', sizeof(system_settings.password));    
    strcpy(system_settings.mqtt_hostname, MQTT_BROKER);
    strcpy(system_settings.username, MQTT_USERNAME);
    strcpy(system_settings.password, MQTT_PASS);    
    
    system_settings.mqtt_port = MQTT_PORT;
    deepSleepEnb = 1;
    deepSleepTime = 120;
    loraPcktSleepCnt = 0;
    dataSendInterval = 30;
    mqttLoraToggle = 0;
    otaManual = 0;    
    strcpy(otaUrl, "https://otas.waeevcontrol.com");
    bme_temp_offset = -3.0;
    bme_humd_offset = 10;
    strcpy(uLabel, "3f");
    #ifdef ONE_WIRE_TEMP_SENSOR
    waterWinterThreshold = 0.0;
    waterSummerThreshold = 0.0;
    #endif
  }
  json["mqtt_hostname"] = system_settings.mqtt_hostname;
  json["mqtt_port"] = system_settings.mqtt_port;
  json["username"] = system_settings.username;
  json["password"] = system_settings.password;
  json["use_wifi"] = system_settings.use_wifi;
  //  json["sub_topic"] = system_settings.sub_topic;
  //  json["status_topic"] = system_settings.status_topic;
  //  json["on_message"] = system_settings.on_message;
  //  json["off_message"] = system_settings.off_message;

#ifdef lora_beelan
  json["devEui"] = system_settings.devEui;
  json["appEui"] = system_settings.appEui;
  json["appKey"] = system_settings.appKey;
#endif

#ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
  // if(device_config.device_type == ahu_board){
  //  modbus rtu
  json["baud_rate"] = system_settings.baud_rate;
  json["parity"] = system_settings.parity;
  json["slave_id"] = system_settings.slave_id;
  Serial.println("Write to json from struct: ");
  Serial.println(system_settings.baud_rate);
  Serial.println(system_settings.parity);
  Serial.println(system_settings.slave_id);
  //}
#endif
  json["deepSleep_Enb"] = deepSleepEnb;
  json["deepSleep_Time"] = deepSleepTime;
  json["loraPack_sleepCnt"] = loraPcktSleepCnt;
  json["dataSend_Int"] = dataSendInterval;
  json["mqttLora_Toggle"] = mqttLoraToggle;
  json["ota_manual"] = otaManual;
  json["ota_url"] = otaUrl;
  json["temp_offset"] = bme_temp_offset;
  json["humd_offset"] = bme_humd_offset;
  json["unit_label"] = uLabel;
  #ifdef ONE_WIRE_TEMP_SENSOR
  json["water_winter_threshold"] = waterWinterThreshold;
  json["water_summer_threshold"] = waterSummerThreshold;
  #endif
  serializeJson(json, Serial);
  serializeJson(json, configFile);
  configFile.close();
  Serial.println();
}

int readFSParameters(void)
{
  //if (SPIFFS.begin())
  //{
    if (SPIFFS.exists("/config.json"))
    {
      File configFile = SPIFFS.open("/config.json", "r");
      if (configFile)
      {        
        size_t size = configFile.size();
        std::unique_ptr<char[]> buf(new char[size + 1]);
        configFile.readBytes(buf.get(), size);
        buf[size] = '\0';
        configFile.close();

        JsonDocument json;
        DeserializationError error = deserializeJson(json, (const char*) buf.get());

        if(error)
        {
          Serial.print("JSON Parsing Failed: ");
          Serial.println(error.c_str());
          return 1;
        }
        
        if (system_settings.write_to_eeprom != 5)
        {
          //Serial.println(F("wifi parameters not saved to eeprom"));
          //serializeJson(json, Serial);
          
          strcpy(system_settings.mqtt_hostname, json["mqtt_hostname"]);
          system_settings.mqtt_port = json["mqtt_port"];
          system_settings.use_wifi = json["use_wifi"];
          strcpy(system_settings.username, json["username"]);
          strcpy(system_settings.password, json["password"]);
          
          #ifdef lora_beelan
          strcpy((char *)system_settings.devEui, json["devEui"]);
          strcpy((char *)system_settings.appEui, json["appEui"]);
          strcpy((char *)system_settings.appKey, json["appKey"]);
          #endif

          #ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
          system_settings.baud_rate = json["baud_rate"];
          system_settings.parity = json["parity"];
          system_settings.slave_id = json["slave_id"];
          #endif
      
          deepSleepEnb = json["deepSleep_Enb"];
          deepSleepTime = json["deepSleep_Time"];
          loraPcktSleepCnt = json["loraPack_sleepCnt"];
          dataSendInterval = json["dataSend_Int"];
          mqttLoraToggle = json["mqttLora_Toggle"];
          otaManual = json["ota_manual"];
          strcpy((char *)otaUrl, json["ota_url"]);
          bme_temp_offset = json["temp_offset"];
          bme_humd_offset = json["humd_offset"];
          strcpy((char *)uLabel, json["unit_label"]);
          #ifdef ONE_WIRE_TEMP_SENSOR
          waterWinterThreshold = json["water_winter_threshold"];
          waterSummerThreshold = json["water_summer_threshold"];
          #endif
          EEPROM.put(addr, system_settings);
          EEPROM.commit();
        }
        else
        {
          system_settings.write_to_eeprom = 0;
          EEPROM.put(addr, system_settings);
          EEPROM.commit();
          writeFSParameters();
        }
        Serial.print(system_settings.mqtt_hostname);
        Serial.print(":");
        Serial.print(system_settings.mqtt_port);
        Serial.print(",");
        Serial.print(system_settings.username);
        Serial.print(",");
        Serial.println(system_settings.password);
        Serial.print("SleepEnb:");
        Serial.print(deepSleepEnb);
        Serial.print(",SleepTime:");
        Serial.print(deepSleepTime);
        Serial.print(",SleepCnt:");
        Serial.println(loraPcktSleepCnt);
        Serial.print("Data Send Int:");
        Serial.println(dataSendInterval);
        Serial.print("MTT/LORA Toggle:");
        Serial.println(mqttLoraToggle);
        Serial.print("OTA Manual:");
        Serial.println(otaManual);
        Serial.print("OTA URL:");
        Serial.println(otaUrl);
        Serial.print("Temp Offset:");
        Serial.println(bme_temp_offset);
        Serial.print("Humidity Offset:");
        Serial.println(bme_humd_offset);
        Serial.print("Unit Label:");
        Serial.println(uLabel);
        #ifdef ONE_WIRE_TEMP_SENSOR
        Serial.print("Water Winter Threshold:");
        Serial.println(waterWinterThreshold);
        Serial.print("Water Summer Threshold:");
        Serial.println(waterSummerThreshold);
        #endif
        return 0;
      }
      else
        Serial.println("failed to open the file!");
    }
    else
      Serial.println("file doesn't exists!");
  //}
  //else
  //{
  //  Serial.println("failed to mount FS");
  //}
  return 1;
}

void write_device_config(void)
{
  // save the custom parameters to FS
  // if (shouldSaveConfig) {
  Serial.println("saving Device config To JSON");
  JsonDocument doc;
  Serial.println("Device config json doc");
  JsonObject json = doc.to<JsonObject>();
  Serial.println("Device config json object");
  // start eeprom, and get the data from it in settings struct
  //   EEPROM.begin(512);
  EEPROM.get(addr_dt_e, device_config);
  Serial.println("Device config get struct from eeprom");

  json["device type"] = device_config.device_type;
  /*json["controllable"] = (unsigned char)device_config.controllable;
  json["bme"] = (unsigned char)device_config.bme;
  json["mics"] = (unsigned char)device_config.mics;
  json["fsp"] = (unsigned char)device_config.fsp;
  json["presence"] = (unsigned char)device_config.presence;
  json["pm"] = (unsigned char)device_config.pm;*/
  Serial.println("Device config json nodes added");

  File configFile = SPIFFS.open("/device_config.json", "w");
  Serial.println("Device config file openig");
  if (!configFile)
  {
    Serial.println("failed to open Device config file for writing");
    json["device type"] = "waeev-ifcmu-3fu-v2";
    json["controllable"] = 1;
    json["bme"] = 1;
    json["mics"] = 0;
    json["fsp"] = 0;
    json["presence"] = 0;
    json["pm"] = 0;
  }
  serializeJson(json, Serial);
  serializeJson(json, configFile);
  Serial.println("Device config should close");
  configFile.close();
}

void deviceConfig(char conf_exists)
{
  //Serial.println("In deviceConfig function");
  char err = 0;

  if (!conf_exists)
  {
    Serial.println("Device config file not exist");
    goto END;
  }
  //   EEPROM.begin(512);
  EEPROM.get(addr_dt_e, device_config);
  if (conf_exists == 1 && device_config.ota_update == 5)
  {
    DEBUG_PRINTLN("create and write to config file");
    Serial.println("ota update = true");

    device_config.ota_update = 0;
    EEPROM.put(addr_dt_e, device_config);
    EEPROM.commit();
    // Read Configraution from eeprom and write it to json
    write_device_config();
  }
  else if (conf_exists == 1 && device_config.ota_update != 5)
  {
    Serial.println("ota update = false");
    // Read Configraution from eeprom and write it to json
    //Serial.println("Read from eeprom");
    //Serial.println(device_config.device_type);
    //Serial.println(device_config.ota_update);
    //    EEPROM.begin(512);
    //    EEPROM.get(addr_dt_e, device_config);
    
    if (SPIFFS.exists("/device_config.json"))
    {
      File configFile = SPIFFS.open("/device_config.json", "r");
      if (configFile)
      {
        size_t size = configFile.size();
        std::unique_ptr<char[]> buf(new char[size + 1]);
        configFile.readBytes(buf.get(), size);
        buf[size] = '\0';
        configFile.close();

        JsonDocument json;
        DeserializationError error = deserializeJson(json, (const char*) buf.get());

        if(error)
        {
          Serial.print("JSON Parsing Failed: ");
          Serial.println(error.c_str());
          err = 1;
          goto END;
        }
        
        strcpy(device_config.device_type, json["device type"]); 
        Serial.print("Device Type: ");
        Serial.println(device_config.device_type);           
        /*device_config.controllable = json["controllable"];          
        device_config.bme = json["bme"];
        device_config.mics = json["mics"];
        device_config.fsp = json["fsp"];
        device_config.presence = json["presence"];
        device_config.pm = json["pm"]; */       
      }
      else
        Serial.println("failed to open the file");
    }
    else
      Serial.println("device_config does not exist!");
    
  }

END:
  if (err)
  {
    strcpy(device_config.device_type, "waeev sensor");
    /*device_config.controllable = 1;
    device_config.bme = 1;
    device_config.mics = 0;
    device_config.fsp = 0;
    device_config.presence = 0;
    device_config.pm = 0;*/
    device_config.ota_update = 0;
  }  
  EEPROM.put(addr_dt_e, device_config);
  EEPROM.commit();  
}

char initSPIFFS(void)
{
  char conf_exist, device_conf_exist = 0;

  //EEPROM.begin(1024);
  //EEPROM.get(addr, system_settings);  

  // start the flash file system
  if (!SPIFFS.begin(true))
  {
    Serial.println("Failed to mount file system");
    return 1;
  }

  // list SPIFFS contents
  File root = SPIFFS.open("/");
  if (!root)
  {
    Serial.println("- failed to open directory");
    return 1;
  }
  if (!root.isDirectory())
  {
    Serial.println(" - not a directory");
    return 1;
  }
  File file = root.openNextFile();
  while (file)
  {
    if (file.isDirectory())
    {
      //DEBUG_PRINT("  DIR : ");
      //DEBUG_PRINTLN(file.name());
    }
    else
    {
      // DEBUG_PRINT("  FILE: ");
      // DEBUG_PRINT(file.name());
      if (strcmp(file.name(), "config.json") == 0)
      {
        conf_exist = 1;
        //DEBUG_PRINT("config file exist\n");
      }
      else if (strcmp(file.name(), device_config_file) == 0)
      {
        device_conf_exist = 1;
        //DEBUG_PRINT("Device config file exist\n");
      }

      //DEBUG_PRINT("\tSIZE: ");
      //DEBUG_PRINTLN(file.size());
    }
    file = root.openNextFile();
  }
  //Serial.print("file exist: ");
  //Serial.println(conf_exist);
  //Serial.print("system_settings.ota_update: ");
  //Serial.println(system_settings.ota_update);
  // check if configuration file exist and if true read settings structure from it else write to implement it
  if (conf_exist == 1 /*&& system_settings.ota_update != 5*/)
  {
    //Serial.println("system_settings.ota_update = false should read");
    readFSParameters();
  }
  /*else if (conf_exist == 1 && system_settings.ota_update == 5)
  {
    Serial.println("system_settings.ota_update = true should Write after OTA");
    DEBUG_PRINTLN("create and write to config file");

    system_settings.ota_update = 0;
    EEPROM.put(addr, system_settings);
    EEPROM.commit();
    // Read Configraution from eeprom and write it to json
    writeFSParameters();
  }*/

  deviceConfig(device_conf_exist);
  return 1;
}
