#include <WiFi.h> // Load Wi-Fi library
#include <FS.h>
#include "SPIFFS.h"
#include <string.h>
#include <WebServer.h>
#include "ArduinoJson.h"
#include <Arduino.h>
#include "main.h"

#include <FS.h>
#include "SPIFFS.h"
#include <EEPROM.h>
#include "MQTT.h"

// struct settings temp=
//{
//   "talky-things.com",
//   1883,
//   "hadron",
//   "hadron^2019",
//   false,
//   false,
//   1,
////  "sub_topic",
////  "status_topic",
////  "on",
////  "off",
//#ifdef ahu_board
////if(device_config.device_type == ahu_board){
//  9600, /* baud rate */
//  SERIAL_8N2, /*number of bits , parity, stop bit  */
//  10, /* slave id */
//  //}
//#endif
//#ifdef lora_beelan
//"0000000000000001",
//"0000000000000001",
//"00000000000000000000000000000001",
//
//#endif
// 123
//};

const char device_config_file[] = "/device_config.json";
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

uint addr = 109;
uint addr_dt_e = 1; // MQTT_HOSTNAME_LENGTH + MQTT_USERNAME_LENGTH + MQTT_PASSWORD_LENGTH + MQTT_SUB_TOPIC_LENGTH + MQTT_STATUS_TOPIC_LENGTH + ON_MESSAGE_LENGTH + OFF_MESSAGE_LENGTH + MQTT_PWM_MAX_LENGTH + 2;

extern struct devices device_config;

/**
    write the SPIFFS parameters, for our case they are:
    mqtt_hostname
    username
    password
    sub_topic
    status_topic
    on_message
    off_message
*/
void writeFSParameters(void)
{
  //struct settings temp = {0};

  // save the custom parameters to FS
  // if (shouldSaveConfig) {
  Serial.println("saving config To JSON");
  DynamicJsonDocument doc(1024);
  JsonObject json = doc.to<JsonObject>();

  // start eeprom, and get the data from it in settings struct
  //   EEPROM.begin(512);

  //EEPROM.get(addr, temp);

/*  
  if (temp.write_flag == 123)
  { // if 123 take values from eprom
    memcpy(&system_settings, &temp, sizeof(struct settings));

  } // else take values from default
  */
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
  
  serializeJson(json, Serial);
  serializeJson(json, configFile);
  configFile.close();
  Serial.println();
}

/**
    read the SPIFFS saved parameters, for our case they are \n
    mqtt_hostname
    username
    password
    sub_topic
    status_topic
    on_message
    off_message

    @return 0: no errors\n
            1: failed to read the parameters.
*/
int readFSParameters(void)
{
  // read configuration from FS json
  Serial.println("mounting FS...");
  //  EEPROM.begin(512);
  //  EEPROM.get(addr, system_settings);

  if (SPIFFS.begin())
  {
    Serial.println("mounted file system");
    if (SPIFFS.exists("/config.json"))
    {
      // file exists, reading and loading
      DEBUG_PRINTLN("reading config file");
      File configFile = SPIFFS.open("/config.json", "r");
      if (configFile)
      {
        DEBUG_PRINTLN("opened config file");
        size_t size = configFile.size();
        // Allocate a buffer to store contents of the file.
        std::unique_ptr<char[]> buf(new char[size]);
        configFile.readBytes(buf.get(), size);
        DynamicJsonDocument json(1024);
        auto error = deserializeJson(json, buf.get());
        if (error)
        {
          Serial.print(F("deserializeJson() failed with code "));
          Serial.println(error.c_str());
          return 1;
        }
        if (system_settings.write_to_eeprom != 5)
        {
          Serial.println(F("wifi parameters not saved to eeprom"));
          serializeJson(json, Serial);
          DEBUG_PRINTLN("\nparsed json");

          if (json.containsKey("mqtt_hostname"))
            strcpy(system_settings.mqtt_hostname, json["mqtt_hostname"]);
          else
            Serial.println("failed to load json config");
          if (json.containsKey("mqtt_port"))
          {
            system_settings.mqtt_port = json["mqtt_port"];
          }
          if (json.containsKey("use_wifi"))
          {
            system_settings.use_wifi = json["use_wifi"];
          }
          if (json.containsKey("username"))
            strcpy(system_settings.username, json["username"]);
          if (json.containsKey("password"))
            strcpy(system_settings.password, json["password"]);
#ifdef lora_beelan
          if (json.containsKey("devEui"))
            strcpy((char *)system_settings.devEui, json["devEui"]);
          if (json.containsKey("appEui"))
            strcpy((char *)system_settings.appEui, json["appEui"]);
          if (json.containsKey("appKey"))
            strcpy((char *)system_settings.appKey, json["appKey"]);
#endif
            //        if (json.containsKey("sub_topic"))
            //          strcpy(system_settings.sub_topic, json["sub_topic"]);
            //        if (json.containsKey("status_topic"))
            //          strcpy(system_settings.status_topic, json["status_topic"]);
            //        if (json.containsKey("on_message"))
            //          strcpy(system_settings.on_message, json["on_message"]);
            //        if (json.containsKey("off_message"))
            //          strcpy(system_settings.off_message, json["off_message"]);

#ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
          // if(device_config.device_type == ahu_board){
          if (json.containsKey("baud_rate"))
          {
            system_settings.baud_rate = json["baud_rate"];
          }
          if (json.containsKey("parity"))
          {
            system_settings.parity = json["parity"];
          }
          if (json.containsKey("slave_id"))
          {
            system_settings.slave_id = json["slave_id"];
          }
          //}
      #endif
      
          if (json.containsKey("deepSleep_Enb"))
            deepSleepEnb = json["deepSleep_Enb"];
          if (json.containsKey("deepSleep_Time"))
            deepSleepTime = json["deepSleep_Time"];
           if (json.containsKey("loraPack_sleepCnt"))
            loraPcktSleepCnt = json["loraPack_sleepCnt"];
          if (json.containsKey("dataSend_Int"))
            dataSendInterval = json["dataSend_Int"];
          if (json.containsKey("mqttLora_Toggle"))
            mqttLoraToggle = json["mqttLora_Toggle"];
          if (json.containsKey("ota_manual"))
            otaManual = json["ota_manual"];
          if (json.containsKey("ota_url"))
            strcpy((char *)otaUrl, json["ota_url"]);
          if (json.containsKey("temp_offset"))
            bme_temp_offset = json["temp_offset"];
          if (json.containsKey("humd_offset"))
            bme_humd_offset = json["humd_offset"];
            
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
        Serial.println(String(system_settings.mqtt_hostname) + ":" + String(system_settings.mqtt_port) + "," + String(system_settings.username) + "," + String(system_settings.password));
        Serial.print("SleepEnb:" + String(deepSleepEnb));
        Serial.print(",SleepTime:" + String(deepSleepTime));
        Serial.println(",SleepCnt:" + String(loraPcktSleepCnt));
        Serial.println("Data Send Int:" + String(dataSendInterval));
        Serial.println("MTT/LORA Toggle:" + String(mqttLoraToggle));
        Serial.println("OTA Manual:" + String(otaManual));
        Serial.println("OTA URL:" + String(otaUrl));
        Serial.println("Temp Offset:" + String(bme_temp_offset));
        Serial.println("Humidity Offset:" + String(bme_humd_offset));
        return 0;
      }
      else
        Serial.println("failed to open the file!");
    }
    else
      Serial.println("file doesn't exists!");
  }
  else
  {
    Serial.println("failed to mount FS");
  }
  return 1;
}

/**
    write the SPIFFS parameters, for device type file they are:
    device type
    controllable
    bme
    mics;
    fsp;
    presence;
    pm;
    ota_update;

*/
void write_device_config(void)
{

  // save the custom parameters to FS
  // if (shouldSaveConfig) {
  Serial.println("saving Device config To JSON");
  DynamicJsonDocument doc(1024);
  Serial.println("Device config json doc");
  JsonObject json = doc.to<JsonObject>();
  Serial.println("Device config json object");
  // start eeprom, and get the data from it in settings struct
  //   EEPROM.begin(512);
  EEPROM.get(addr_dt_e, device_config);
  Serial.println("Device config get struct from eeprom");

  json["device type"] = device_config.device_type;
  json["controllable"] = device_config.controllable;
  json["bme"] = device_config.bme;
  json["mics"] = device_config.mics;
  json["fsp"] = device_config.fsp;
  json["presence"] = device_config.presence;
  json["pm"] = device_config.pm;
  Serial.println("Device config json nodes added");

  File configFile = SPIFFS.open("/device_config.json", "w");
  Serial.println("Device config file openig");
  if (!configFile)
  {
    Serial.println("failed to open Device config file for writing");
    json["device type"] = "waeev-ifcmu-3f-cs";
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
  Serial.println("In deviceConfig function");
  char err = 0;

  if (!conf_exists)
  {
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
    Serial.println("Read from eeprom");
    Serial.println(device_config.device_type);
    Serial.println(device_config.ota_update);
    //    EEPROM.begin(512);
    //    EEPROM.get(addr_dt_e, device_config);

    if (SPIFFS.begin())
    {
      if (SPIFFS.exists(device_config_file))
      {
        File configFile = SPIFFS.open(device_config_file, "r");
        if (configFile)
        {
          size_t size = configFile.size();
          // Allocate a buffer to store contents of the file.
          std::unique_ptr<char[]> buf(new char[size]);
          configFile.readBytes(buf.get(), size);
          DynamicJsonDocument json(500);
          auto error = deserializeJson(json, buf.get());
          if (error)
          {
            goto END;
          }
          serializeJson(json, Serial);
          if (json.containsKey("device type"))
          {
            Serial.println("json has device type node");
            strcpy(device_config.device_type, json["device type"]);            
          }
          else
            err = 1;

          if (json.containsKey("controllable"))
          {
            Serial.println("json has controllable node");
            device_config.controllable = json["controllable"];
          }
          else
            err = 1;

          if (json.containsKey("bme"))
          {
            Serial.println("json has bme node");
            device_config.bme = json["bme"];
          }
          else
            err = 1;

          if (json.containsKey("mics"))
          {
            Serial.println("json has mics node");
            device_config.mics = json["mics"];
          }
          else
            err = 1;

          if (json.containsKey("fsp"))
          {
            Serial.println("json has fsp node");
            device_config.fsp = json["fsp"];
          }
          else
            err = 1;

          if (json.containsKey("presence"))
          {
            Serial.println("json has presence node");
            device_config.presence = json["presence"];
          }
          else
            err = 1;

          if (json.containsKey("pm"))
          {
            Serial.println("json has pm node");
            device_config.pm = json["pm"];
          }
          else
            err = 1;
        }
        else
          Serial.println("failed to open the file!");
      }
      else
        Serial.println("file does not exist!");
    }
    else
      Serial.println("failed to begin spiffs!");
  }

END:
  if (err)
  {
    strcpy(device_config.device_type, "waeev sensor");
    device_config.controllable = 1;
    device_config.bme = 1;
    device_config.mics = 0;
    device_config.fsp = 0;
    device_config.presence = 0;
    device_config.pm = 0;
    device_config.ota_update = 0;
  }
  Serial.println("Put to EEPROM!");
  EEPROM.put(addr_dt_e, device_config);
  EEPROM.commit();
  Serial.println("After commit to EEPROM!");
}
/**



  @return error 0 : no errors
                1: error intializing
*/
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
      //DEBUG_PRINT("  FILE: ");
      //DEBUG_PRINT(file.name());
      if (strcmp(file.name(), "/config.json") == 0)
      {
        conf_exist = 1;
        DEBUG_PRINT("\tconfig file exist");
      }
      else if (strcmp(file.name(), device_config_file) == 0)
      {
        device_conf_exist = 1;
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
    Serial.println("system_settings.ota_update = false should read");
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
}
