#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <SPIFFS.h>
#include "MQTT.h"
#include <PubSubClient.h>
#include "fsparameter.h"
#include "SensorsReading.h"
#include "main.h"
#include <EEPROM.h>
#include "lora_beelan.h"

extern uint addr;

extern bool reset_flag;
#ifndef wall_sleep


#ifdef fan_drive
extern int receved_fan_speed;
#endif
extern enum mqtt_connection_status g_mqtt_connection_status;
extern struct settings system_settings;
extern struct reading sensors_reading;
extern PubSubClient mqttclient;


/*
  for server if not found page
  @param *request AsyncWebServerRequest
*/
void notFound(AsyncWebServerRequest *request) {

  request->send(404, "text/plain", "Not found");
}

/**
   handle /getParameters route. this route fills the index.html parameters like firmware version, WiFi Strength ,MQTT Connectivity and mac address
   response example {"FWV":"1.0.0","WiFi":"4%","MQTT":"Connected", "MacAddress":"30:AE:A4:FE:F6:8C"}
   FWV stands for Firmware version , WiFi stands for WiFi Strength , MQTT stands for MQTT connectivity, and MacAddress stands for Mac Address
*/
void get_parameters(AsyncWebServerRequest *request) {
  uint8_t MAC_array[6];
  char mac_char_arr[20];
  WiFi.macAddress(MAC_array);
  sprintf(mac_char_arr, "%02X:%02X:%02X:%02X:%02X:%02X", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);
  String json = "{";
  json += "\"FWV\": \"" + String(FIRMWARE_VERSION) + "\" ,\"WiFi\": \"" + String(WiFi.RSSI()) + " dBm\" \
  ,\"MacAddress\": \"" + String(mac_char_arr) + "\"" + ",\"MQTT\": \"" + String((g_mqtt_connection_status != DISCONNECTED) ? "Connected" : "Not connected") + "\""
          +  ",\"IP\": \"" + WiFi.localIP().toString() + "\"" ;
  json += "}";

  // send the json
  //request->send(200, "text/json", json);

  AsyncWebServerResponse *response = request->beginResponse(200, "text/json", json);
  //response->addHeader("Access-Control-Allow-Origin", "*");

  request->send(response);
}

/**
   handle /getParameters route. this route fills the index.html sensors readings parameters like MQ135 sensor, Temperature sensor , light sensor, accelerometer and PIR sensor
   response example {"temp":"24 C","Light":"333 lx","MQ135":"4", "acceleration":"X: -2.43  Y: -6.55  Z: -7.14  m/s^2", "PIR" : "True"}
   T stands for Temperature degree , L stands for Light Level , M stands for MQ135 sensor, A stands for Accelerometer, S stands for sound sensor,
   P stands for PIR sensor, M_C stands for MICS_CO2, M_V stands for MICS_V, B_T stands for BME_Temprature, B_P stands for BME_Pressure,
   B_H stands for BME_Humidity, B_G stands for BME_Gas,  B_A stands for BME_Altitude,and F_P stands for FSP_Pressure
*/
void get_sensors_reading(AsyncWebServerRequest *request) {

  char Accelerometer[50];
  char PIR_value[10];
  char IONA_value[10];

#ifdef ADXL
  sprintf(Accelerometer, "\"X: %.2f Y: %.2f Z: %.2f\"", sensors_reading.acc_x, sensors_reading.acc_y, sensors_reading.acc_z);
  DEBUG_PRINT("Acceleration String: ");
  DEBUG_PRINT(Accelerometer);
#endif

  #ifdef envs_card
  DEBUG_PRINT("PIR struct value: ");
  DEBUG_PRINT(sensors_reading.PIR);
  if (sensors_reading.PIR == 0)
    sprintf(PIR_value, "\"False\"");
  else if (sensors_reading.PIR == 1)
    sprintf(PIR_value, "\"True\"");
  #endif

  #ifdef wim_nd_lxx
  DEBUG_PRINT("IONA struct value: ");
  DEBUG_PRINT(sensors_reading.IONA);
  if (sensors_reading.IONA == 0)
    sprintf(IONA_value, "\"False\"");
  else if (sensors_reading.PIR == 1)
    sprintf(IONA_value, "\"True\"");
  #endif

  char json[1000];
/**
#if defined(ahu_board)
//if(device_config.device_type == ahu_board){

  sensors_reading.bosch_BME_WQI
  snprintf(json, 1000, "{\"c_i\": %.2f,\"M_C\": %.2f, \"M_V\": %.2f,"\
           "\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, \"B_A\": %.2f,"\
           "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f, \"F_P\": %d, \"PM1\": %d, \"PM25\": %d, \"PM10\": %d }",
           sensors_reading.bosch_BME_iaq,sensors_reading.MICS_CO2, sensors_reading.MICS_VOC,
           sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure, sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
            sensors_reading.BME_Altitude, sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq,
           sensors_reading.bosch_BME_co2Equivalent, sensors_reading.bosch_BME_breathVocEquivalent,sensors_reading.bosch_BME_WQI, sensors_reading.FSP_Pressure, sensors_reading.pm1,
           sensors_reading.pm25, sensors_reading.pm10);
           //}

#elif defined(wall_board)
//else if(device_config.device_type == wall_board){
  snprintf(json, 1000, "{\"c_i\": %.2f,\"M_C\": %.2f, \"M_V\": %.2f,"\
           "\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, \"B_A\": %.2f," \
           "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f, \"PM1\": %d, \"PM25\": %d, \"PM10\": %d }",
           sensors_reading.bosch_BME_iaq,sensors_reading.MICS_CO2, sensors_reading.MICS_VOC, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure, 
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas, sensors_reading.BME_Altitude, 
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent, 
           sensors_reading.bosch_BME_breathVocEquivalent,sensors_reading.bosch_BME_WQI, sensors_reading.pm1, sensors_reading.pm25, sensors_reading.pm10);

//}
#elif defined(waeev_board) //waeev standard
//else if(device_config.device_type == "waeev_board"){

if(isnan(sensors_reading.light))
{
  sensors_reading.light=0;
}

#ifdef ionizer 
 snprintf(json, 1000, "{\"c_i\": %.2f,\"M\": %d, \"P\": %s, \"A\": %s, \"S\": %d, "\
           "\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, \"B_A\": %.2f," \
           "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f,\"L\": %.2f, \"PM1\": %d, \"PM25\": %d, \"PM10\": %d, \"i_pos\": %d, \"i_neg\": %d }",
            sensors_reading.bosch_BME_iaq,sensors_reading.MQ135, PIR_value, Accelerometer, sensors_reading.sound, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure, 
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas, sensors_reading.BME_Altitude, 
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent, 
           sensors_reading.bosch_BME_breathVocEquivalent,sensors_reading.bosch_BME_WQI,sensors_reading.light,sensors_reading.pm1, sensors_reading.pm25, sensors_reading.pm10,sensors_reading.ion_pos_avg,sensors_reading.ion_neg_avg);

#else

 snprintf(json, 1000, "{\"c_i\": %.2f,\"M\": %d, \"P\": %s, \"A\": %s, \"S\": %d, "\
           "\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, \"B_A\": %.2f," \
           "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f,\"L\": %.2f, \"PM1\": %d, \"PM25\": %d, \"PM10\": %d}",
            sensors_reading.bosch_BME_iaq,sensors_reading.MQ135, PIR_value, Accelerometer, sensors_reading.sound, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure, 
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas, sensors_reading.BME_Altitude, 
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent, 
           sensors_reading.bosch_BME_breathVocEquivalent,sensors_reading.bosch_BME_WQI,sensors_reading.light,sensors_reading.pm1, sensors_reading.pm25, sensors_reading.pm10);


#endif

#elif defined(bosch_BME680) // If the bosch_BME680 is used
  snprintf(json, 1000, "{\"c_i\": %.2f,\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, \"B_A\": 0," \
           "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f}",
            sensors_reading.bosch_BME_iaq,sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure, sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.BME_Altitude, sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq,
           sensors_reading.bosch_BME_co2Equivalent, sensors_reading.bosch_BME_breathVocEquivalent,sensors_reading.bosch_BME_WQI);
#elif defined(BME680) // If the adafruit_BME680 is used
  snprintf(json, 1000, "{\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, \"B_A\": %.2f}",
           sensors_reading.BME_Temprature, sensors_reading.BME_Pressure, sensors_reading.BME_Humidity, sensors_reading.BME_Gas,
           sensors_reading.BME_Altitude);
#endif
//}

  //#endif
  DEBUG_PRINTLN("\nSending get_sensors_reading");
  DEBUG_PRINTLN(json);
  // send the json
*/
  //request->send(200, "text/json", json);
  
  AsyncWebServerResponse *response = request->beginResponse(200, "text/json", json);
  //response->addHeader("Access-Control-Allow-Origin", "*");

  request->send(response);
}

/**
   handle /getSettings route this route fill the settings.htm form with the previous
   initialized values. useful so that the user will not re-fill everything when needs to change single parameter.
   response example {"hn":"mqtt1.senate.org.nz", "un":amr, "pass":"thediylife","pub":"topic1",sub:"topic2",
   "onmes_topic":"on","ofmes_topic":"off"}
*/
void get_settings(AsyncWebServerRequest *request) {

  char json[500] = {0};
#ifdef modbus_rtu
#ifdef lora_beelan
//  snprintf(json, 500, "{\"hn\": \"%s\" ,\"un\": \"%s\",\"pass\": \"%s\" ,\"sub\": \"%s\" ,\"st_topic\": \"%s\",\"onmes_topic\": \"%s\",\"ofmes_topic\": \"%s\",\"br\":%d,\"p\":%d,\"sid\":%d}",
snprintf(json, 500, "{\"hn\": \"%s\" ,\"un\": \"%s\",\"pass\": \"%s\" ,\"br\":%d,\"p\":%d,\"sid\":%d,\"di\": \"%s\",\"api\": \"%s\",\"apk\": \"%s\"}",
           system_settings.mqtt_hostname, system_settings.username,
           system_settings.password,
//           system_settings.sub_topic, system_settings.status_topic,
//           system_settings.on_message,system_settings.off_message,
           system_settings.baud_rate,system_settings.parity,
           system_settings.slave_id,system_settings.devEui,system_settings.appEui,system_settings.appKey
            );
 #else
snprintf(json, 500, "{\"hn\": \"%s\" ,\"un\": \"%s\",\"pass\": \"%s\" ,\"br\":%d,\"p\":%d,\"sid\":%d}",
           system_settings.mqtt_hostname, system_settings.username,
           system_settings.password,
//           system_settings.sub_topic, system_settings.status_topic,
//           system_settings.on_message,system_settings.off_message,
           system_settings.baud_rate,system_settings.parity,
           system_settings.slave_id
            );

 #endif

 
#else
#ifdef lora_beelan
//snprintf(json, 500, "{\"hn\": \"%s\" ,\"un\": \"%s\",\"pass\": \"%s\" ,\"sub\": \"%s\" ,\"st_topic\": \"%s\",\"onmes_topic\": \"%s\",\"ofmes_topic\": \"%s\"}",
snprintf(json, 500, "{\"hn\": \"%s\" ,\"un\": \"%s\",\"pass\": \"%s\",\"di\": \"%s\",\"api\": \"%s\",\"apk\": \"%s\"}",
        system_settings.mqtt_hostname, system_settings.username,
        system_settings.password,system_settings.devEui,system_settings.appEui,system_settings.appKey
//        ,
//        system_settings.sub_topic, system_settings.status_topic,
//        system_settings.on_message,system_settings.off_message
        );  
#else
snprintf(json, 500, "{\"hn\": \"%s\" ,\"un\": \"%s\",\"pass\": \"%s\"}",
        system_settings.mqtt_hostname, system_settings.username,
        system_settings.password
//        ,
//        system_settings.sub_topic, system_settings.status_topic,
//        system_settings.on_message,system_settings.off_message
        );  
#endif 
#endif       
  // send the json
  //request->send(200, "text/json", json);

  AsyncWebServerResponse *response = request->beginResponse(200, "text/json", json);
  //response->addHeader("Access-Control-Allow-Origin", "*");

  request->send(response);
  //  webserver.send(200, "text/json", json);

  DEBUG_PRINTLN("\nSending get_settings");
  DEBUG_PRINTLN(json);
}

/**
   /set_settings route. this handles the submit button for the form on the settings.htm webpage.
   current parameters handled "controller id", "mqtt_hostname", mqtt unsername "username", mqtt password "password",
   mqtt subscribe topic "subscribe", mqtt publish topic "publish".
   It then save the parameters to the json config file and re initialize MQTT.
*/
void set_settings(AsyncWebServerRequest *request) {

  DEBUG_PRINT("Settings...");
  String retFileName = "/index.htm";
  int paramsNr = request->params();
  DEBUG_PRINT("paramsNr: ");
  DEBUG_PRINTLNDEC(paramsNr);

  EEPROM.begin(512);
  EEPROM.get(addr, system_settings);

  if (paramsNr >= 1)
  {
    for (int i = 0; i < paramsNr - 1; i++) {
      AsyncWebParameter* p = request->getParam(i);

      DEBUG_PRINTLN("In response arg is: " );
      if (p->name() == "submit") {

        DEBUG_PRINT("submit arg:\t");
        DEBUG_PRINTLN(p->value());
      }
      if (p->name() == "mqtt_hostname") { //&& (webserver.arg("mqtt_hostname").length() > 0)) {
        DEBUG_PRINT("User entered:\t");
        p->value().toCharArray(system_settings.mqtt_hostname, 50);
        DEBUG_PRINTLN(system_settings.mqtt_hostname);
      }
      if (p->name() == "username") { //&& (webserver.arg("username").length() > 0)) {
        DEBUG_PRINT("User entered:\t");
        p->value().toCharArray(system_settings.username, 50);
        DEBUG_PRINTLN(system_settings.username);
      }
      if (p->name() == "password") { //&& (webserver.arg("password").length() > 0)) {
        DEBUG_PRINT("User entered:\t");
        p->value().toCharArray(system_settings.password, 50);
        DEBUG_PRINTLN(system_settings.password);
      }
#ifdef lora_beelan

    if (p->name() == "devEui") { //&& (webserver.arg("username").length() > 0)) {
            DEBUG_PRINT("User entered:\t");
            p->value().toCharArray((char*)system_settings.devEui, 30);
            DEBUG_PRINTLN(system_settings.devEui);
          }
    if (p->name() == "appEui") { //&& (webserver.arg("username").length() > 0)) {
                DEBUG_PRINT("User entered:\t");
                p->value().toCharArray((char*)system_settings.appEui, 30);
                DEBUG_PRINTLN(system_settings.appEui);
              }
    if (p->name() == "appKey") { //&& (webserver.arg("username").length() > 0)) {
                DEBUG_PRINT("User entered:\t");
                p->value().toCharArray((char*)system_settings.appKey, 40);
                DEBUG_PRINTLN(system_settings.appKey);
              }

#endif
#ifdef modbus_rtu     
      if (p->name() == "baud_rate") { 
        DEBUG_PRINT("User entered:\t");
        system_settings.baud_rate = p->value().toInt();
        DEBUG_PRINTLN(system_settings.baud_rate);
      }
      if (p->name() == "parity") { 
        DEBUG_PRINT("User entered:\t");
        system_settings.parity = p->value().toInt();
        DEBUG_PRINTLN(system_settings.parity);
      }   
       if (p->name() == "slave_id") { 
        DEBUG_PRINT("User entered:\t");
        system_settings.slave_id = p->value().toInt();
        DEBUG_PRINTLN(system_settings.slave_id);
      }   
#endif           
    }
    EEPROM.put(addr, system_settings);
    EEPROM.commit();
    writeFSParameters();

    mqttclient.disconnect();
#ifdef modbus_rtu       
    init_modbusrtu();
#endif 
//#ifdef lora_beelan
//    lora_init();
//#endif // beelan lora 
  
    //    DEBUG_PRINT("After EEPROM.commit");

    return request->send(SPIFFS, "/success.htm", "text/html");

  }

  //  saveSystemVariables(SYSTEM_SETTINGS_ADDRESS);

}

String getContentType(String filename){
  if(filename.endsWith(".png"))
    return "image/png";
  else if(filename.endsWith(".gif"))
    return "image/gif";
  else if(filename.endsWith(".jpg"))
    return "image/jpg";
  else if(filename.endsWith(".ico"))
    return "image/x-icon";
}

bool handleLogoFile(AsyncWebServerRequest *request, String path){
  Serial.println("handleLogoFile: " + path);
  String contentType = getContentType(path);
  if(SPIFFS.exists(path)){
    Serial.println("File exist: " + path);
    request->send(SPIFFS, path, contentType);
    return true;
  }
  return false;
}

void handlelogo(AsyncWebServerRequest *request){
  DEBUG_PRINTLN("handleLogoFile: " );

  #ifdef wall_board
    char icon[] = "/waeev.png";
  #endif

  #ifdef ahu_board
  //if(device_config.device_type == ahu_board){
    //char icon[] = "/ahu.png";
    //}
  #endif 

  #ifdef waeev_board
    char icon[] = "/waeev.png";
  #endif

  AsyncWebServerResponse *response = request->beginResponse(200, "text/plain", icon);
  //response->addHeader("Access-Control-Allow-Origin", "*");
  request->send(response); 

  // #ifdef wall_board
  //   request->send(200, "text/plain", "/waeev.png");
  //   //handleLogoFile(request, "/waeev.png");
  // #endif
  //  #ifdef ahu_board
  //   request->send(200, "text/plain", "/ahu.png");
  //   //handleLogoFile(request, "/ahu.png");
  // #endif
  // #ifdef waeev_board
  //   request->send(200, "text/plain", "/waeev.png");
  //   //handleLogoFile(request, "/waeev.png");
  // #endif
  }
#ifdef fan_drive
void handleControl(AsyncWebServerRequest *request){
  DEBUG_PRINTLN("handleLogoFile: " );

  char responsestr[10];
  if(receved_fan_speed == 0 ){
    strcpy(responsestr,"off");
  }
  else if (receved_fan_speed <= 15 ){
    strcpy(responsestr,"low");
  }
  else if (receved_fan_speed <= 35 ){
    strcpy(responsestr,"med");
  }

  else if(receved_fan_speed >= 35)
  {
    strcpy(responsestr,"high");
  }
  AsyncWebServerResponse *response = request->beginResponse(200, "text/plain", responsestr);
  //response->addHeader("Access-Control-Allow-Origin", "*");
  request->send(response); 
  }

void handleControlPost(AsyncWebServerRequest *request) {
  String message;
  if (request->hasParam("value",true)) {
      message = request->getParam("value",true)->value();
      if(message.equals("off")){
        receved_fan_speed = 0;
      }
      else if(message.equals("low")){
        receved_fan_speed = 15;
      }
      else if(message.equals("med")){
        receved_fan_speed = 35;
      }
      else if(message.equals("high")){
        receved_fan_speed = 60;
      } 
      control(receved_fan_speed);        
  } else {
      message = "No message sent";
  }
  AsyncWebServerResponse *response = request->beginResponse(200, "text/plain", message);
  //response->addHeader("Access-Control-Allow-Origin", "*");
  request->send(response);
}
#endif

#endif

/**
*reset controller. this handles the reset button for the form on the settings.htm webpage.   
*/
void reset_controller(AsyncWebServerRequest *request) {

  DEBUG_PRINT("Settings...");
  String retFileName = "/index.htm";
  int paramsNr = request->params();
  DEBUG_PRINT("paramsNr: ");
  DEBUG_PRINTLNDEC(paramsNr);

  if (paramsNr >= 1)
  {
    for (int i = 0; i < paramsNr - 1; i++) {
      AsyncWebParameter* p = request->getParam(i);

      DEBUG_PRINTLN("In response arg is: " );
      if (p->name() == "Reset") {

        DEBUG_PRINT("submit arg:\t");
        DEBUG_PRINTLN(p->value());
        reset_flag = true;
      }     

    }    

    return request->send(SPIFFS, "text/plain", "Controller restart");

  }

}
