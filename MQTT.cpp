#include "MQTT.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <PubSubClient.h>
// #include "ModbusIP_ESP8266.h"
#include "main.h"
//#include <ModbusMaster.h>
#include "firmware_update.h"
#include "SensorsReading.h"
#ifdef modbus_rtu
#include "app_modbus_slave.h"
extern uint8_t becaFwVerType;
#endif

//extern ModbusMaster beca;
extern const char *topicRoot;

extern bool startup_message;
extern int fan_speed;
enum mqtt_connection_status g_mqtt_connection_status = DISCONNECTED;
extern char status_json[STATUS_JSON_SIZE];
/// mqtt setting up
WiFiClient espClient;
PubSubClient mqttclient(espClient);
extern struct settings system_settings;
extern char sub_msg[MAX_SUBSCRIBE_MESSAGE_LENGTH];
// Modbus Registers Offsets
extern const int LED_COIL = 100;
// ModbusIP object
// extern ModbusIP mb;
extern uint32_t status_time;
extern char sub_topic[50];
extern char sub_topic_1[50];
extern struct devices device_config;
RelayState relay_state = ON;
uint32_t last_reading_time = 0;
#ifdef fan_drive
extern int receved_fan_speed;
#endif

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
#ifdef lora_beelan
extern void sendLoraPacket(uint8_t);
#endif

extern uint16_t dataSendInterval;
extern uint8_t mqttLoraToggle;
extern uint8_t otaManual;
extern uint8_t deepSleepEnb;
extern uint16_t deepSleepTime; // 5 seconds
extern char otaUrl[50];
extern uint8_t espResetCmd;
extern uint8_t otaUpdateCmd;
extern float bme_temp_offset;
extern int8_t bme_humd_offset;
extern char uLabel[15];

#ifdef ONE_WIRE_TEMP_SENSOR
extern float waterWinterThreshold;
extern float waterSummerThreshold;
#endif

void startup()
{
  if (mqttclient.connected())
  {
    char json[120];
    uint8_t MAC_array[6];
    char topic[60];
    WiFi.macAddress(MAC_array);
    memset(json, 0, 120);
    memset(topic, 0, 60);
    sprintf(topic, "waeev/%02x%02x%02x%02x%02x%02x/startup",
            MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);

    snprintf(json, 120, "{\"fv\":\"" FIRMWARE_VERSION "\",\"device type\":\"%s\",\"controllable\":%d}", device_config.device_type, device_config.controllable);
    mqttclient.publish(topic, json, true);
  }
}
#ifdef fan_drive
/* reports the control status on mqtt broker */
void control_status(int val)
{
  if (mqttclient.connected())
  {
    char json[10];
    char topic[60];
    uint8_t MAC_array[6];
    WiFi.macAddress(MAC_array);
    memset(topic, 0, 60);
    sprintf(topic, "waeev/%02x%02x%02x%02x%02x%02x/control/out",
            MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);

    memset(json, 0, 10);
    snprintf(json, 10, "%d",
             val);
    mqttclient.publish(topic, json);
  }
}

/* function to write initial control startup values on broker so to align mqtt and cloud upon first start insert by mapo 20-5-21  */
void control_startup(int val)
{
  if (mqttclient.connected())
  {
    char strup_json[10];
    char strup_topic[60];
    uint8_t MAC_array[6];
    WiFi.macAddress(MAC_array);
    memset(strup_topic, 0, 60);
    sprintf(strup_topic, "waeev/%02x%02x%02x%02x%02x%02x/control/in",
            MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);

    memset(strup_json, 0, 10);
    snprintf(strup_json, 10, "%d",
             val);
    mqttclient.publish(strup_topic, strup_json);
  }
}
#endif
void heartbeat(void)
{
  if (mqttclient.connected())
  {
    uint32_t uptime = (uint32_t)(millis() / 1000.0);
    uint32_t l_last_reading_time = (millis() - last_reading_time) / 1000;
    char json[120];
    char topic[60];
    uint8_t MAC_array[6];
    WiFi.macAddress(MAC_array);
    memset(topic, 0, 60);
    sprintf(topic, "waeev/%02x%02x%02x%02x%02x%02x/live/out",
            MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);

    memset(json, 0, 120);
#ifdef fan_drive
    snprintf(json, 120, "{\"uptime\":%ld,\"lastreadingtime\":%ld,\"control\":%d}",
             uptime, l_last_reading_time, receved_fan_speed);
#else
    snprintf(json, 120, "{\"uptime\":%ld,\"lastreadingtime\":%ld}",
             uptime, l_last_reading_time);
#endif
    mqttclient.publish(topic, json);
  }
}

void baseline_sub(char *sub_str)
{
  char topic[60];
  uint8_t MAC_array[6];
  WiFi.macAddress(MAC_array);
  memset(topic, 0, 60);
  sprintf(topic, "waeev/%02x%02x%02x%02x%02x%02x/%s", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5], sub_str);
  mqttclient.subscribe(topic, 1);
}

void heartbeat_sub(void)
{
  baseline_sub("live/in");
}
#ifdef fan_drive
void control_sub(void)
{
  baseline_sub("control/in");
}
#endif
/*Send status periodically to MQTT.
    construct JSON string
    {"uptime":123,"AP name":"name","AP MAC":"32432453224","RSSI":"-32 dbm"}
*/
void MQTT_Periodic_status(void)
{
  if (mqttclient.connected())
  {
    char status_json[500];
    
    uint32_t uptime = (uint32_t)(millis() / 1000.0);
    char ssid[20], ap_mac[20];
    unsigned char *bssid;
    WiFi.SSID().toCharArray(ssid, 20);
    bssid = WiFi.BSSID();
    snprintf(ap_mac, 20, "%02X:%02X:%02X:%02X:%02X:%02X", bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);
    memset(status_json, 0, 500);
    
    snprintf(status_json, 500, "{\"uptime\":%d,\"AP name\":\"%s\",\"AP MAC\":\"%s\",\"RSSI\":\"%d dbm\",\"Local IP\":\"%s\",\"MQTT Broker\":\"%s:%d\",\"OTA Server\":\"%s\",\"Unit Label\":\"%s\"}", uptime, ssid, ap_mac, WiFi.RSSI(), WiFi.localIP().toString().c_str(), system_settings.mqtt_hostname, system_settings.mqtt_port, otaUrl, uLabel);
    

    // mqttclient.publish(system_settings.status_topic, status_json);
    Serial.println(status_json);
    mqttclient.publish(sub_topic, status_json);
  memset(status_json, 0, 500);
#ifdef battery_op
    snprintf(status_json, 500, "{\"OTA manual\":\"%d\",\"Data Send Int\":\"%d\",\"MqttLora toggle\":\"%d\",\"Sleep Enable\":\"%d\",\"Sleep Time\":\"%d\",\"Battery\":\"%.2f\",\"Temperature Offset\":\"%.1f\",\"Humidity Offset\":\"%d\"}", otaManual, dataSendInterval, mqttLoraToggle, deepSleepEnb, deepSleepTime, battery_voltage, bme_temp_offset, bme_humd_offset);
#elif defined (ONE_WIRE_TEMP_SENSOR)
    snprintf(status_json, 500, "{\"OTA manual\":\"%d\",\"Data Send Int\":\"%d\",\"MqttLora toggle\":\"%d\",\"Sleep Enable\":\"%d\",\"Sleep Time\":\"%d\",\"Temperature Offset\":\"%.1f\",\"Humidity Offset\":\"%d\",\"Water Winter Threshold\":\"%.1f\",\"Water Summer Threshold\":\"%.1f\"}", otaManual, dataSendInterval, mqttLoraToggle, deepSleepEnb, deepSleepTime, bme_temp_offset, bme_humd_offset, waterWinterThreshold, waterSummerThreshold);
#else
    snprintf(status_json, 500, "{\"OTA manual\":\"%d\",\"Data Send Int\":\"%d\",\"MqttLora toggle\":\"%d\",\"Sleep Enable\":\"%d\",\"Sleep Time\":\"%d\",\"Temperature Offset\":\"%.1f\",\"Humidity Offset\":\"%d\"}", otaManual, dataSendInterval, mqttLoraToggle, deepSleepEnb, deepSleepTime, bme_temp_offset, bme_humd_offset);
#endif
  Serial.println(status_json);
    mqttclient.publish(sub_topic_1, status_json);    
  }
  else
  {
    Serial.println("MQTT not connected");
  }
}

/**
   initialize the MQTT client with the HOSTNAME and the PORT from the system_settings structure, set the callback function for
   subscription messages. then tries to connect to the server.
*/
void MQTT_init()
{
  espClient.setTimeout(60000);
  int hostname_len = strlen(system_settings.mqtt_hostname);
#ifndef wall_sleep
  //DEBUG_PRINT("hostname len: ");
  //DEBUG_PRINTLNDEC(hostname_len);
#endif
  Serial.print("Connecting to Mqtt broker: ");
  Serial.print(system_settings.mqtt_hostname);
  Serial.print(',');
  Serial.println(system_settings.mqtt_port);
  mqttclient.setServer(system_settings.mqtt_hostname, system_settings.mqtt_port);
  Serial.print("Broker connected status: ");
  Serial.println(mqttclient.connected());                    
  mqttclient.setCallback(callback);
  mqttclient.setBufferSize(350);  
}

/**
   a callback function which is called when new messages arrive at the client..
   compare the message body and set it to enum DoorLockState object
   @param topic the topic of recived mqtt message
   @param payload the payload of recived mqtt message
   @param length the length of the message payload
*/
void callback(char *topic, byte *payload, unsigned int length)
{
  // DEBUG_PRINTLN("Message arrived [");
  // DEBUG_PRINT(topic);
  // DEBUG_PRINTLN("] ");

  // char str[length];
  if (length < MAX_SUBSCRIBE_MESSAGE_LENGTH)
  { 
    memset(sub_msg, 0, MAX_SUBSCRIBE_MESSAGE_LENGTH);
    memcpy(sub_msg, payload, length);
    DEBUG_PRINT("Payload: ");
    DEBUG_PRINTLN(sub_msg);
    
    uint16_t setValue = atoi((char *)sub_msg);
    char s_topic[50];
    memset(s_topic, 0, 50);
    memcpy(s_topic, topic, strlen(topic));
    Serial.println(s_topic);
    
#ifdef fan_drive
    if (strstr(s_topic, "control/in"))
    {
      // if (!strcmp(s_topic, system_settings.pwm_topic))
      receved_fan_speed = atoi(sub_msg);
      // DEBUG_PRINTLN("---------- Control /IN line 215 mqtt ----------");
      control(receved_fan_speed);
      control_status(receved_fan_speed);
    }
#endif
    if (strstr(s_topic, "live/in"))
    {
      heartbeat();
    }
    const char *beca_topic = "thermostat/";
    char topicRoot_waeev[60];
    uint8_t MAC_array[6];
    WiFi.macAddress(MAC_array);
    memset(topicRoot_waeev, 0, 60);
    sprintf(topicRoot_waeev, "waeev/%02x%02x%02x%02x%02x%02x/%swrite/", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5], beca_topic);
    
    uint8_t validCmdRcvd = 0;

    // Get the suffix after the root topic for efficient comparison
    int rootLen = strlen(topicRoot_waeev);
    if (strlen(topic) > rootLen && strncmp(topic, topicRoot_waeev, rootLen) == 0) {
        char* suffix = topic + rootLen;
        
        if (strcmp(suffix, "power") == 0) {
            writeBecaData(PARA_POWER, setValue);
        }
        else if (strcmp(suffix, "fan") == 0) {
            writeBecaData(PARA_FAN_SPEED, setValue);
        }
        else if (strcmp(suffix, "mode") == 0) {
            writeBecaData(PARA_MODE, setValue);
        }
        else if (strcmp(suffix, "lock") == 0) {
            writeBecaData(PARA_LOCK, setValue);
        }
        else if (strcmp(suffix, "target") == 0) {
            writeBecaData(PARA_TARGET_TEMP, setValue);
        }
        else if (strcmp(suffix, "min") == 0) {
            writeBecaData(PARA_MIN, setValue);
        }
        else if (strcmp(suffix, "hour") == 0) {
            writeBecaData(PARA_HOUR, setValue);
        }
        else if (strcmp(suffix, "week") == 0) {
            writeBecaData(PARA_WEEK, setValue);
        }
        else if (strcmp(suffix, "becatempoffset") == 0) {
            if(becaFwVerType == BECA_FW_VER_006 || becaFwVerType == BECA_FW_VER_002U) writeBecaData(PARA_TEMP_OFFSET, setValue);
        }
        else if (strcmp(suffix, "controlfan") == 0) {
            if(becaFwVerType == BECA_FW_VER_006 || becaFwVerType == BECA_FW_VER_002U) writeBecaData(PARA_FAN_CONTROL, setValue);
        }
        else if (strcmp(suffix, "buttonlock") == 0) {
            if(becaFwVerType == BECA_FW_VER_006 || becaFwVerType == BECA_FW_VER_002U) writeBecaData(PARA_BUTTON_LOCK, setValue);
        }
        else if (strcmp(suffix, "mintempset") == 0) {
            if(becaFwVerType == BECA_FW_VER_006 || becaFwVerType == BECA_FW_VER_002U) writeBecaData(PARA_MIN_SET_TEMP, setValue);
        }
        else if (strcmp(suffix, "maxtempset") == 0) {
            if(becaFwVerType == BECA_FW_VER_006 || becaFwVerType == BECA_FW_VER_002U) writeBecaData(PARA_MAX_SET_TEMP, setValue);
        }
        else if (strcmp(suffix, "deadzonetemp") == 0) {
            if(becaFwVerType == BECA_FW_VER_006 || becaFwVerType == BECA_FW_VER_002U) writeBecaData(PARA_DEAD_ZONE_TEMP, setValue);
        }
        else if (strcmp(suffix, "screenbright") == 0) {
            if(becaFwVerType == BECA_FW_VER_006) writeBecaData(PARA_SCREEN_BRIGHT, setValue);
        }
        else if (strcmp(suffix, "sleepen") == 0) {
            if (setValue == 1) {
                Serial.println("Sleep Enable");
                updateDeepSleepMode(1);
            }
            else {
                Serial.println("Sleep Disable");
                updateDeepSleepMode(0);
            }
            validCmdRcvd = 4;
            espResetCmd = 1;
        }
        else if (strcmp(suffix, "sleeptime") == 0) {
            updateDeepSleepTime(setValue);
            Serial.print("Sleep Time:");
            Serial.println(setValue);
            validCmdRcvd = 5;
        }
        else if (strcmp(suffix, "mqttbroker") == 0) {
            updateMqttBroker(sub_msg);
            Serial.print("MQTT Broker:");
            Serial.println(sub_msg);
            validCmdRcvd = 6;
            reconnect();
        }
        else if (strcmp(suffix, "mqttusername") == 0) {
            updateMqttUsername(sub_msg);
            Serial.print("MQTT Username:");
            Serial.println(sub_msg);
            validCmdRcvd = 6;
            reconnect();
        }
        else if (strcmp(suffix, "mqttpass") == 0) {
            updateMqttPass(sub_msg);
            Serial.print("MQTT Password:");
            Serial.println(sub_msg);
            validCmdRcvd = 6;
            reconnect();
        }
        else if (strcmp(suffix, "mqttport") == 0) {
            updateMqttPort(setValue);
            Serial.print("MQTT Port:");
            Serial.println(sub_msg);
            validCmdRcvd = 6;
            reconnect();
        }
        else if (strcmp(suffix, "reset") == 0) {
            espResetCmd = 1;      
        }
        else if (strcmp(suffix, "ota") == 0) {
            Serial.println("OTA Command received");
            otaUpdateCmd = 1;
        }
        else if (strcmp(suffix, "datasendinterval") == 0) {
            updateDataSendInt(setValue);
            Serial.print("Data Send Interval:");
            Serial.println(setValue);
            validCmdRcvd = 5;   
        }
        else if (strcmp(suffix, "mqtt-lora-toggle") == 0) {
            updateMqttLoraToggle(setValue);
            Serial.print("MQTT/LORA Toggle:");
            Serial.println(setValue);
            validCmdRcvd = 5;            
        }
        else if (strcmp(suffix, "otamanual") == 0) {
            updateOtaManual(setValue);
            Serial.print("OTA Manual:");
            Serial.println(setValue);
            validCmdRcvd = 5;
        }
        else if (strcmp(suffix, "otaurl") == 0) {
            updateOtaUrl(sub_msg);
            Serial.print("OTA URL:");
            Serial.println(sub_msg);
            validCmdRcvd = 6;
        }
        else if (strcmp(suffix, "toffset") == 0) {
            float tmp = atof(sub_msg);
            updateTempOffset(tmp);
            Serial.print("Temp Offset:");
            Serial.println(tmp);
            validCmdRcvd = 2;
        }
        else if (strcmp(suffix, "hoffset") == 0) {
            int8_t tmp = atoi(sub_msg);
            updateHumdOffset(tmp);
            Serial.print("Humidity Offset:");
            Serial.println(tmp);
            validCmdRcvd = 2;
        }
        else if (strcmp(suffix, "ulabel") == 0) {
            Serial.print("Unit Label:");
            Serial.println(sub_msg);
            updateUnitLabel(sub_msg);      
            validCmdRcvd = 6;
        }
        #ifdef ONE_WIRE_TEMP_SENSOR
        else if (strcmp(suffix, "wwlt") == 0) {
            float tmp = atof(sub_msg);
            updateWaterWinterThreshold(tmp);
            Serial.print("Water Winter Threshold:");
            Serial.println(tmp);
            validCmdRcvd = 5;
        }
        else if (strcmp(suffix, "wsht") == 0) {
            float tmp = atof(sub_msg);
            updateWaterSummerThreshold(tmp);
            Serial.print("Water Summer Threshold:");
            Serial.println(tmp);
            validCmdRcvd = 5;
        }
        #endif
    }
  
    if(validCmdRcvd)
    {
      MQTT_Periodic_status();
      #ifdef lora_beelan
      if (mqttLoraToggle != 2)
      {
        if (validCmdRcvd == 2)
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
      }
      #endif
    }
  }
}

/*
    if mqttclient not connected reconnect
*/
void MQTT_loop()
{
  /* STATUS_MESSAGE_PUBLIS_INTERVAL defined in main.h set 10000 ms
  this function check every set period the mqtt connection status and in case reconnects */

  if (millis() - status_time > STATUS_MESSAGE_PUBLIS_INTERVAL)
  {
    //    MQTT_Periodic_status();
    status_time = millis();
    // DEBUG_PRINTLN("---------- Line 254 MQTT Loop Relay State:  ");
    // DEBUG_PRINTLN(relay_state);
  }
  if (!mqttclient.connected())
  {
    g_mqtt_connection_status = DISCONNECTED;
    reconnect();
  }
}

/*
    Use the hostname and user name and password to connect to the mqtt broker
*/
void reconnect()
{
  // Loop until we're reconnected
  if (!mqttclient.connected())
  {
#ifndef wall_sleep
    Serial.print("Attempting MQTT connection...");
#endif
    Serial.print(system_settings.mqtt_hostname);
    Serial.print(":");
    Serial.print(system_settings.mqtt_port);
    Serial.print(",");
    Serial.print(system_settings.username);
    Serial.print(",");
    Serial.println(system_settings.password);

    char clientId[32] = {0};
    snprintf(clientId, sizeof(clientId), "%s%x", device_config.device_type, random(0xffff));
    //     DEBUG_PRINT("system_settings.username: ");
    //     DEBUG_PRINT(system_settings.username);
    //     DEBUG_PRINT("system_settings.password: ");
    //     DEBUG_PRINT(system_settings.password);
    Serial.print("Mqtt Client ID:");
    Serial.println(clientId);
    // Attempt to connect with username and password

    if (strcmp(system_settings.username, "") && strcmp(system_settings.password, ""))
    {
      if (strlen(system_settings.mqtt_hostname) && strlen(system_settings.mqtt_hostname) < MQTT_HOSTNAME_LENGTH && mqttclient.connect(clientId, system_settings.username, system_settings.password,0,0,0,0,0))
      {
        g_mqtt_connection_status = CONNECTED;
      }
    }
    else
    { // Attempt to connect -without- username and password
      // DEBUG_PRINTLN("no user name or password");
    if (mqttclient.connect(clientId,NULL,NULL,0,0,0,0,0))                            
      //if (strlen(system_settings.mqtt_hostname) && strlen(system_settings.mqtt_hostname) < MQTT_HOSTNAME_LENGTH && mqttclient.connect(clientId.c_str()))
      {
        g_mqtt_connection_status = CONNECTED;
      }
    }

    if (g_mqtt_connection_status == CONNECTED)
    {
#ifndef wall_sleep
      Serial.println("MQTT Connected");
      char topic[80];
      char *beca_topic = "thermostat/";
      char topicRoot_waeev[60];
      uint8_t MAC_array[6];
      WiFi.macAddress(MAC_array);
      memset(topicRoot_waeev, 0, 60);
      sprintf(topicRoot_waeev, "waeev/%02x%02x%02x%02x%02x%02x/%s", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5], beca_topic);
      sprintf(topic, "%swrite/#", topicRoot_waeev);
      mqttclient.subscribe(topic,1);
      // ... and resubscribe if  system_settings.sub_topic is empty it disconnect so fill it
//      if (system_settings.sub_topic != "")
//      {
//        mqttclient.subscribe(system_settings.sub_topic);
//        //system_settings.pwm_topic="fan";
//      }
#ifdef fan_drive
      control_sub();
#endif
#endif // to send startup also on sleep
      heartbeat_sub();
      if (startup_message)
      {
        startup_message = false;
        // set_relay_on(); //set relay on at first start
        // control(40); //Set Relay on at first start
        startup();
      }
      // #endif // wall_sleep   to send startup also on sleep
    }
    else
    {
      // reconnect_time = millis();
      g_mqtt_connection_status = DISCONNECTED;
#ifndef wall_sleep
      Serial.print("failed, rc=");
      Serial.println(mqttclient.state());
      // Serial.println(" try again later..");
#endif
      // Wait 5 seconds before retrying
      //      delay(5000);
    }
  }
}

/**
   construct status topic string according to
   the device MAC address
   ex: "Device/3e:3a:33:2b:11:00/Status"
*/
void construct_status_topic(void)
{
  uint8_t MAC_array[6];
  //  memset(status_topic, 0, 50);
  WiFi.macAddress(MAC_array);
  sprintf(sub_topic, "waeev/%02x%02x%02x%02x%02x%02x/status", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);
  DEBUG_PRINT("sub_topic: ");
  DEBUG_PRINTLN(sub_topic);
  sprintf(sub_topic_1, "waeev/%02x%02x%02x%02x%02x%02x/status_1", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);
  DEBUG_PRINT("sub_topic_1: ");
  DEBUG_PRINTLN(sub_topic_1);
}

/*Send sensors reading periodically to MQTT.
    construct topic string
    ex: "Device/3e:3a:33:2b:11:00/Sensor"
   @param sensor the sensor name
   @param sensor value
*/
void MQTT_Periodic_sensor(const char *sensor, const char *sensor_value)
{
  if (mqttclient.connected())
  {
    char sensor_topic[50];
    uint8_t MAC_array[6];
    last_reading_time = millis();
    WiFi.macAddress(MAC_array);
    sprintf(sensor_topic, "waeev/%02x%02x%02x%02x%02x%02x/%s", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5], sensor);
    // DEBUG_PRINTLN("Sensor topic: ");
    //  Serial.println(sensor_topic);
    //  Serial.println(sensor_value);
    if (mqttclient.connected())
    {
      // DEBUG_PRINTLN("mqttclient.connected ");
      mqttclient.publish(sensor_topic, sensor_value, true);
      return;
    }
  }
  Serial.println("MQTT not connected");
}
