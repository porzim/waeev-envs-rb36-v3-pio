#include "MQTT.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <PubSubClient.h>
// #include "ModbusIP_ESP8266.h"
#include "main.h"
#include <ModbusMaster.h>
#include "firmware_update.h"
#include "SensorsReading.h"

extern ModbusMaster beca;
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

extern void sendModbusError(uint8_t);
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

    snprintf(json, 120, "{\"fv\":\"" FIRMWARE_VERSION "\",\"type\":\"%s\",\"controllable\":%d}", device_config.device_type, device_config.controllable);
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
    
    snprintf(status_json, 500, "{\"uptime\":%d,\"AP name\":\"%s\",\"AP MAC\":\"%s\",\"RSSI\":\"%d dbm\",\"Local IP\":\"%s\",\"MQTT Broker\":\"%s:%d\",\"OTA Server\":\"%s\"}", uptime, ssid, ap_mac, WiFi.RSSI(), WiFi.localIP().toString().c_str(), system_settings.mqtt_hostname, system_settings.mqtt_port, otaUrl);
    

    // mqttclient.publish(system_settings.status_topic, status_json);
    Serial.println(status_json);
    mqttclient.publish(sub_topic, status_json);
  memset(status_json, 0, 500);
#ifdef battery_op
    snprintf(status_json, 500, "{\"OTA manual\":\"%d\",\"Data Send Int\":\"%d\",\"MqttLora toggle\":\"%d\",\"Sleep Enable\":\"%d\",\"Sleep Time\":\"%d\",\"Battery\":\"%.2f\",\"Temperature Offset\":\"%.1f\",\"Humidity Offset\":\"%d\"}", otaManual, dataSendInterval, mqttLoraToggle, deepSleepEnb, deepSleepTime, battery_voltage, bme_temp_offset, bme_humd_offset);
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
  DEBUG_PRINT("hostname len: ");
  DEBUG_PRINTLNDEC(hostname_len);
#endif
Serial.print("Connecting to Mqtt broker: ");
  Serial.print(String(system_settings.mqtt_hostname));
  Serial.println(String(system_settings.mqtt_port));
  mqttclient.setServer(system_settings.mqtt_hostname, system_settings.mqtt_port);
  Serial.print("Broker connected status: ");
  Serial.println(mqttclient.connected());                    
  mqttclient.setCallback(callback);
}

/**
   send the parameters required by publishing
   mqtt messages . called on receiving a binarry from 433 receiver
   @param t string for the topic.
   @param b string for the message.
   @param retain bool for the retain statuse of the sending message.
*/
void MQTT_Log(const char *t, const char *b, bool retain)
{
  if (mqttclient.connected())
  {
    int topic_len = strlen(t);
    int binary_len = strlen(b);

    if (topic_len && binary_len)
    {
      mqttclient.publish(t, b, retain);
    }
  }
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
    String mytopic = (char *)topic;
    uint16_t setValue = atoi((char *)sub_msg);
    char s_topic[50];
    memset(s_topic, 0, 50);
    memcpy(s_topic, topic, strlen(topic));
    Serial.println(s_topic);
    //    if (!strcmp(s_topic, system_settings.sub_topic))
    //    {
    //        // compare the message and set it to enum RelayState object
    //        if (!strcmp(sub_msg, system_settings.off_message))
    //        {
    //          set_relay_off();
    //        }
    //        else if (!strcmp(sub_msg, system_settings.on_message))
    //        {
    //          set_relay_on();
    //        }
    //    }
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
    char *beca_topic = "thermostat/";
    char topicRoot_waeev[60];
    uint8_t MAC_array[6];
    WiFi.macAddress(MAC_array);
    memset(topicRoot_waeev, 0, 60);
    sprintf(topicRoot_waeev, "waeev/%02x%02x%02x%02x%02x%02x/%s", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5], beca_topic);
    uint8_t result;
  uint8_t validCndRcvd = 0;
    // Update the power register
    if (mytopic == (String)topicRoot_waeev + "write/power")
    {
      result = beca.writeSingleRegister(0, setValue);

      if (result == beca.ku8MBSuccess)
      {
        Serial.println("Power updated");
      }
      else
      {
        Serial.print("Power update failed: ");
        sendModbusError(result);
      }
    }

    // Update the fan register
    if (mytopic == (String)topicRoot_waeev + "write/fan")
    {
      result = beca.writeSingleRegister(1, setValue);

      if (result == beca.ku8MBSuccess)
      {
        Serial.println("Fan updated");
      }
      else
      {
        Serial.print("Fan update failed: ");
        sendModbusError(result);
      }
    }

    // Update the mode register
    if (mytopic == (String)topicRoot_waeev + "write/mode")
    {
      result = beca.writeSingleRegister(2, setValue);

      if (result == beca.ku8MBSuccess)
      {
        Serial.println("Mode updated");
      }
      else
      {
        Serial.print("Mode update failed: ");
        sendModbusError(result);
      }
    }

    // Update the lock register
    if (mytopic == (String)topicRoot_waeev + "write/lock")
    {
      result = beca.writeSingleRegister(4, setValue);

      if (result == beca.ku8MBSuccess)
      {
        Serial.println("Lock updated");
      }
      else
      {
        Serial.print("Lock update failed: ");
        sendModbusError(result);
      }
    }

    // Update the target temperature register
    if (mytopic == (String)topicRoot_waeev + "write/target")
    {
      result = beca.writeSingleRegister(3, setValue);

      if (result == beca.ku8MBSuccess)
      {
        Serial.println("Target temperature updated:" + String(atoi((char *)payload)));
      }
      else
      {
        Serial.print("Target temperature update failed: ");
        sendModbusError(result);
      }
    }

    if (mytopic == (String)topicRoot_waeev + "write/sleepen")
    {
      if (setValue == 1)
      {
        Serial.println("Sleep Enable");
        updateDeepSleepMode(1);
      }
      else
      {
        Serial.println("Sleep Disable");
        updateDeepSleepMode(0);
      }
      MQTT_Periodic_status();
      espResetCmd = 1;
    }

    if (mytopic == (String)topicRoot_waeev + "write/sleeptime")
    {
      updateDeepSleepTime(setValue);
      Serial.println("Sleep Time:" + String(setValue));
    validCndRcvd = 1;
    }

    if (mytopic == (String)topicRoot_waeev + "write/mqttbroker")
    {
      updateMqttBroker(sub_msg);
      Serial.println("MQTT Broker:" + String(sub_msg));
    validCndRcvd = 1;
      reconnect();
    }
    if (mytopic == (String)topicRoot_waeev + "write/mqttusername")
    {
      updateMqttUsername(sub_msg);
      Serial.println("MQTT Username:" + String(sub_msg));
    validCndRcvd = 1;
      reconnect();
    }
    if (mytopic == (String)topicRoot_waeev + "write/mqttpass")
    {
      updateMqttPass(sub_msg);
      Serial.println("MQTT Password:" + String(sub_msg));
    validCndRcvd = 1;
      reconnect();
    }
    if (mytopic == (String)topicRoot_waeev + "write/mqttport")
    {
      updateMqttPort(setValue);
      Serial.println("MQTT Port:" + String(sub_msg));
    validCndRcvd = 1;
      reconnect();
    }
    if (mytopic == (String)topicRoot_waeev + "write/reset")
    {
      espResetCmd = 1;      
    }
    if (mytopic == (String)topicRoot_waeev + "write/ota")
    {
      Serial.println("OTA Command received");
      otaUpdateCmd = 1;
    }
    if (mytopic == (String)topicRoot_waeev + "write/datasendinterval")
    {
      updateDataSendInt(setValue);
      Serial.println("Data Send Interval:" + String(setValue));
    validCndRcvd = 1;   
    }
    if (mytopic == (String)topicRoot_waeev + "write/mqtt-lora-toggle")
    {
      updateMqttLoraToggle(setValue);
      Serial.println("MQTT/LORA Toggle:" + String(setValue));
    validCndRcvd = 1;            
    }
    if (mytopic == (String)topicRoot_waeev + "write/otamanual")
    {
      updateOtaManual(setValue);
      Serial.println("OTA Manual:" + String(setValue));
    validCndRcvd = 1;
    }
    if (mytopic == (String)topicRoot_waeev + "write/otaurl")
    {
      updateOtaUrl(sub_msg);
      Serial.println("OTA URL:" + String(sub_msg));
      validCndRcvd = 1;
    }
    if (mytopic == (String)topicRoot_waeev + "write/toffset")
    {
      float tmp = atof(sub_msg);
      updateTempOffset(tmp);
      Serial.println("Temp Offset:" + String(tmp));
      validCndRcvd = 1;
    }
    if (mytopic == (String)topicRoot_waeev + "write/hoffset")
    {
      int8_t tmp = atoi(sub_msg);
      updateHumdOffset(tmp);
      Serial.println("Humidity Offset:" + String(tmp));
      validCndRcvd = 1;
    }
  
    if(validCndRcvd)
    {
      MQTT_Periodic_status();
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
    Serial.println(String(system_settings.mqtt_hostname) + ":" + String(system_settings.mqtt_port) + "," + String(system_settings.username) + "," + String(system_settings.password));

    String clientId = "waeev-ifcmu-3f-cs";
    clientId += String(random(0xffff), HEX);
    //     DEBUG_PRINT("system_settings.username: ");
    //     DEBUG_PRINT(system_settings.username);
    //     DEBUG_PRINT("system_settings.password: ");
    //     DEBUG_PRINT(system_settings.password);

    // Attempt to connect with username and password

    if (strcmp(system_settings.username, "") && strcmp(system_settings.password, ""))
    {
      if (strlen(system_settings.mqtt_hostname) && strlen(system_settings.mqtt_hostname) < MQTT_HOSTNAME_LENGTH && mqttclient.connect(clientId.c_str(), system_settings.username, system_settings.password,0,0,0,0,0))
      {
        g_mqtt_connection_status = CONNECTED;
      }
    }
    else
    { // Attempt to connect -without- username and password
      // DEBUG_PRINTLN("no user name or password");
    if (mqttclient.connect(clientId.c_str(),NULL,NULL,0,0,0,0,0))                            
      //if (strlen(system_settings.mqtt_hostname) && strlen(system_settings.mqtt_hostname) < MQTT_HOSTNAME_LENGTH && mqttclient.connect(clientId.c_str()))
      {
        g_mqtt_connection_status = CONNECTED;
      }
    }

    if (g_mqtt_connection_status == CONNECTED)
    {
#ifndef wall_sleep
      Serial.println("connected");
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
