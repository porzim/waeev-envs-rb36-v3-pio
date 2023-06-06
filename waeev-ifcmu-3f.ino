#include <WiFiClient.h>
#include <PubSubClient.h>
#include <WiFi.h> // Load Wi-Fi library
#include <FS.h>
#include "SPIFFS.h"
#include <string.h>
#include <WebServer.h>
#include <ESPAsyncWebServer.h>
#include <Wire.h>
#include <Adafruit_BMP085.h> // library for use BMP 180 sensor with esp32
#include <BH1750.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <NeoPixelBus.h>
// #include "ArduinoJson.h"
//  wifi manager includes
#include <DNSServer.h>
#include "WiFiManager.h"
#include "main.h"
#include "MQTT.h"
#include "webserver.h"
#include "fsparameter.h"
#include "ADXL345.h"
#include "SensorsReading.h"
#include "wifi_manager_parameters.h"
#include "tsl2561.h"
#include "heltec.h"
#include <EEPROM.h>

#ifdef arduino_ota
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#endif

#ifdef lora
#ifdef C_LORA
#include "lora.h"
#endif
#endif

#ifdef lora_beelan
#ifdef C_LORA
#include "lora_beelan.h"
#endif
#endif

struct devices device_config =
    {
        "wall sensor",
        1,
        1,
        0,
        1,
        0,
        0,
        0};

#ifdef bosch_BME680
#include "bsec.h"
#ifdef wall_sleep
// if(device_config.device_type == wall_sleep){
const uint8_t bsec_config_iaq[] = {
// #include "config/generic_33v_300s_4d/bsec_iaq.txt"
#include "config/generic_18v_3s_4d/bsec_iaq.txt"
};
#include <sys/time.h>
#include <EEPROM.h>
extern RTC_DATA_ATTR uint8_t sensor_state[BSEC_MAX_STATE_BLOB_SIZE];
extern RTC_DATA_ATTR int64_t sensor_state_time;
extern Bsec iaqSensor;
//}
#endif
#endif

#ifdef fan_drive
#include "fan_drive.h"
#endif

// modbus update
// #include "modbus_update_function.h"
// for tcp modbus
//**#include "ModbusIP_ESP8266.h"
// for rtu modbus
// #include "ModbusRTU.h"
#include <ModbusMaster.h>

#include <MQ135.h> // To mesure CO2 in the air
#include "firmware_update.h"

#include "app_watchdog.h"

/*
   LOW_TEMPRATURE for rgb Blue led, NORMAL_TEMPRATURE for rgb Green led, and HIGH_TEMPRATURE for rgb Red led
*/
#define LOW_TEMPRATURE 25
#define NORMAL_TEMPRATURE 26
#define HIGH_TEMPRATURE 27
/*
Define the LED number by unit type
*/
#ifdef NEOPIXEL
#ifdef wim_bd_lxx
#define PIXEL_COUNT 4
#endif
#ifdef wim_nd_lxx
#define PIXEL_COUNT 3
#endif
#ifdef wim_ndq_lxx
#define PIXEL_COUNT 1
#endif
#ifdef wim_bdq_lxx
#define PIXEL_COUNT 1
#endif
#ifdef wim_bdq_w24_rb12_test
#define PIXEL_COUNT 2
#endif
#ifdef wim_ion_bds_l8
#define PIXEL_COUNT 4
#endif
#ifdef wtt_s_wf_160
#define PIXEL_COUNT 11
#endif
#ifdef wll_s_wf_320
#define PIXEL_COUNT 6
#endif
#ifdef wim_ion_bmr_l8
#define PIXEL_COUNT 11
#endif
#endif

#define colorSaturation 128
int is_led_static; /* mapo 29/5/21 variable to manage LED statically or dinamically by IAQ value*/

bool startup_message = false;
bool reset_flag = false;

// Modbus Registers Offsets
const int LED_COIL = 100;

// ModbusIP object
// ModbusIP mb;

// modbus rtu object
#ifdef modbus_rtu
// ModbusRTU mb_rtu;
ModbusMaster beca;
#define SLAVE_ID 1
#endif
const char *topicRoot = "/beca/";
// const ext char *topicRoot_waeev;
uint8_t power, fanSpeed, mode, lock, minu, hour, week, valve, speed;
float targetTemp, roomTemp;
bool modbus_add_success;
bool modbus_add_success_rtu;
unsigned long modbus_timer = 0;

extern WiFiClient espClient;
extern PubSubClient mqttclient;

// char status_json[STATUS_JSON_SIZE];
char sub_msg[MAX_SUBSCRIBE_MESSAGE_LENGTH];
char sub_topic[50];
char sub_topic_1[50];
bool wifi_connected = false;

const byte GPIO_Pin = GPIO_Pin_no; // BUILTIN_LED

#ifdef envs_card
int sound_d_Pin = sound_d_Pin_no;
int sound_a_Pin = sound_a_Pin_no; // ADC1 pin
#endif
#ifdef ahu_card
int FSP_Pin = FSP_Pin_no;
#endif
int is_first_start = 0; /* mapo 29/5/21 to make a check on first system start to enable ionizer on at startup */
int reboot_counter;     /* mapo 29/5/21 a counter to keep track of how many reboot happen */

int onDemandPin = onDemandPin_no;

// Create AsyncWebServer object on port 80
AsyncWebServer async_server(80);

extern enum mqtt_connection_status g_mqtt_connection_status;
extern RelayState relay_state;

// extern Adafruit_ADXL345_Unified accel;

uint32_t reconnect_time = 0;
uint32_t loraReconnect_time = 0;
uint32_t status_time = 0;

// struct settings defined at line 17 MQTT.h

struct settings system_settings =
    {
        MQTT_BROKER,   // mqtt_hostname
        MQTT_PORT,     // mqtt_port
        MQTT_USERNAME, // username
        MQTT_PASS,     // password
        0,             // ota_update
        0,             // write_to_eprom
                       // char sub_topic[MQTT_SUB_TOPIC_LENGTH];
                       // char status_topic[MQTT_STATUS_TOPIC_LENGTH]; //status
                       // char on_message[ON_MESSAGE_LENGTH];
                       // char off_message[OFF_MESSAGE_LENGTH];
                       // char pwm_topic[MQTT_PWM_MAX_LENGTH];
        1,             // use_wifi
                       //  "sub_topic",
#ifdef modbus_rtu
        // if(device_config.device_type == ahu_board){
        9600, /* baud_rate */
        0,    /* parity */
        1,    /* slave id */
              //}
#endif
#ifdef lora_beelan
        LORA_DEVEUI, // devEui
        LORA_APPEUI, // appEui
        LORA_APPKEY, // appKey

#endif
        123 // write_flag
};

struct reading sensors_reading;
//
////AIR SENSOR
// uint8_t AIR = 34; // the pin no. that the MQ135 sensor Analog output connect to it
// MQ135 gasSensor = MQ135(AIR);
// int ppm;
//
// BH1750 lightMeter(0x23);
//
extern byte pri_sensor_pin;
uint32_t sensors_time = 0;
uint32_t send_time = 0;
int UpCount = 0;
uint8_t loraPcktSleepCnt = 0;
uint16_t dataSendInterval = 30;
uint32_t dataSendMs = dataSendInterval * 1000;
uint8_t mqttLoraToggle = 0;
uint8_t otaManual = 0;
char otaUrl[35] = {0};
// static int wifi_connect_retry;

uint8_t deepSleepEnb = 0;
uint8_t deepSleepTime = 5; // 5 seconds
uint addr_deepSleepEn = 500;
uint addr_deepSleepTime = 502;
uint addr_loraPcktSleepCnt = 504;
uint addr_validity = 506;
uint addr_mqttBroker = 513;
uint addr_mqttUsername = 564;
uint addr_mqttPass = 615;
uint addr_mqttPort = 667;
uint addr_dataSendInt = 669;
uint addr_mqttLoraToggle = 671;
uint addr_otaManual = 673;
uint addr_otaUrl = 675;

extern bool loraConnected;

#ifdef fan_drive
int receved_fan_speed = 0;
#endif

#ifdef NEOPIXEL
/*
   Neopixel varibles
*/
const uint16_t PixelCount = PIXEL_COUNT; // this example assumes 4 pixels, making it smaller will cause a failure
const uint8_t PixelPin = PixelPin_no;    // make sure to set this to the correct pin, ignored for Esp8266

NeoPixelBus<NeoGrbFeature, Neo800KbpsMethod> strip(PixelCount, PixelPin);

RgbColor red(colorSaturation, 0, 0);
RgbColor green(0, colorSaturation, 0);
RgbColor blue(0, 0, colorSaturation);
RgbColor white(colorSaturation);
RgbColor black(0);

HslColor hslRed(red);
HslColor hslGreen(green);
HslColor hslBlue(blue);
HslColor hslWhite(white);
HslColor hslBlack(black);
#endif

void loop_without_wifi(void);
void updateDeepSleepMode(uint8_t mode);
void updateDeepSleepTime(uint8_t sleepTime);
void updateMqttBroker(char *);
void updateMqttPort(uint32_t);
void updateMqttUsername(char *);
void updateMqttPass(char *);
void updateDataSendInt(uint16_t);
void updateMqttLoraToggle(uint8_t);
void updateOtaManual(uint8_t);
void updateOtaUrl(char *);

/*
   initalise the server pages requests
*/
void webserver_init(void)
{
  /*
    server handle requests
  */

  async_server.on("/handlelogo", HTTP_GET, handlelogo);

  // send the json string that came from fsparameters to the server
  async_server.on("/getSettings", HTTP_GET, get_settings);
  // Get the new data from server.
  async_server.on("/settings", HTTP_POST, set_settings);

  async_server.on("/getParameters", HTTP_GET, get_parameters);

  async_server.on("/getSensorsReading", HTTP_GET, get_sensors_reading);

  async_server.on("/reset", HTTP_POST, reset_controller);

#ifdef fan_drive
  async_server.on("/control", HTTP_GET, handleControl);
  async_server.on("/control", HTTP_POST, handleControlPost);
#endif

  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");

  async_server.on("/", HTTP_GET, [](AsyncWebServerRequest *request)
                  {
    AsyncWebServerResponse* response = request->beginResponse(SPIFFS, "/index.html", "text/html");
    //response->addHeader("Content-Encoding", "gzip");
    request->send(response); });
  async_server.serveStatic("/", SPIFFS, "/"); //.setDefaultFile("index.html.gz");
  async_server.onNotFound(notFound);

  // Start server
  async_server.begin();
}

void mcu_init()
{
#ifndef wall_sleep
  pinMode(GPIO_Pin, OUTPUT);
#ifdef envs_card
  pinMode(pri_sensor_pin, INPUT);
  // pinMode(sound_a_Pin, INPUT);
#endif
#ifdef ahu_card
  pinMode(FSP_Pin, INPUT);
#endif
#endif

  pinMode(onDemandPin, INPUT);
#ifdef wim_bdq_w24_rb12_test
  pinMode(ion_neg, INPUT);
  pinMode(ion_pos, INPUT);
#endif
  // pinMode(vext5_pin, OUTPUT);

#ifdef ahu_board
#ifdef defined(C_LORA) || defined(C_ESP32)
  pinMode(relay_pin, OUTPUT);
#endif
#endif
/*
   Set pinmodes to the rgb leds pins and sleep relay
*/
#ifdef hw_led_enabled
  // For specific signalling
  // HIGH = enabled
  // Led Clk enables stable on/off as flip/flop logic
  pinMode(led_clk, OUTPUT);
  digitalWrite(led_clk, LOW);

  pinMode(led_blue, OUTPUT);
  pinMode(led_red, OUTPUT);
  pinMode(led_yellow, OUTPUT);
  pinMode(sleep_relay, OUTPUT);
  delay(500);

  // enable readings and RGB led circuits
  digitalWrite(sleep_relay, HIGH);

#endif
}

/*
   Open or close the relay by relay_state
*/
void relay_handle()
{

  /* function to switch phisical relay state based upon relay logic state. once phisical relay state is set
  it also sets relay logic state to IDLE to make it neutral  */

  if (relay_state != IDLE_S)
  {
    if (relay_state == OFF)
    {
      digitalWrite(GPIO_Pin, LOW);
      // DEBUG_PRINTLN("---------- Line 300 Relay State:  ");
      // DEBUG_PRINTLN(relay_state);
      relay_state = IDLE_S;
    }
    else if (relay_state == ON)
    {
      digitalWrite(GPIO_Pin, HIGH);
      // DEBUG_PRINTLN("---------- Line 307 Relay State:  ");
      // DEBUG_PRINTLN(relay_state);
      relay_state = IDLE_S;
    }
  }
}

void sendModbusError(uint8_t result)
{
  String message = "";
  if (result == beca.ku8MBIllegalFunction)
  {
    message = "Illegal function";
  }
  if (result == beca.ku8MBIllegalDataAddress)
  {
    message = "Illegal data address";
  }
  if (result == beca.ku8MBIllegalDataValue)
  {
    message = "Illegal data value";
  }
  if (result == beca.ku8MBSlaveDeviceFailure)
  {
    message = "Slave device failure";
  }
  if (result == beca.ku8MBInvalidSlaveID)
  {
    message = "Invalid slave ID";
  }
  if (result == beca.ku8MBInvalidFunction)
  {
    message = "Invalid function";
  }
  if (result == beca.ku8MBResponseTimedOut)
  {
    message = "Response timed out";
  }
  if (result == beca.ku8MBInvalidCRC)
  {
    message = "Invalid CRC";
  }
  if (message == "")
  {
    message = result;
  }
  Serial.println(message);
  char topic[80];
  char value[30];
  char *beca_topic = "beca";
  char topicRoot_waeev[60];
  uint8_t MAC_array[6];
  WiFi.macAddress(MAC_array);
  memset(topicRoot_waeev, 0, 60);
  sprintf(topicRoot_waeev, "waeev/%02x%02x%02x%02x%02x%02x/%s", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5], beca_topic);
  sprintf(topic, "%serror", topicRoot_waeev);
  mqttclient.publish(topic, message.c_str());
  delay(5);
}

uint8_t readBecaData(void)
{
  uint8_t result = 0;

  result = beca.readHoldingRegisters(0, 10);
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

    roomTemp = ((float)beca.getResponseBuffer(0x08)) / 10.0f;
    Serial.print(F(",Ambient:"));
    Serial.print(roomTemp);

    lock = beca.getResponseBuffer(0x04);
    Serial.print(F(",Lock:"));
    Serial.print(lock);

    valve = beca.getResponseBuffer(0x09);
    Serial.print(F(",Valve:"));
    Serial.print(valve);

    week = beca.getResponseBuffer(0x07);
    Serial.print(F(",Weekday:"));
    Serial.print(week);

    minu = beca.getResponseBuffer(0x05);
    hour = beca.getResponseBuffer(0x06);
    Serial.print(F(",Time:"));
    Serial.println(String(minu) + ':' + String(hour));
  }
  else
  {
    Serial.print(F("Error:"));
    Serial.println(result);
  }
  return result;
}

void sendBecaDataMqtt(void)
{
  if (mqttclient.connected())
  {
    char topic[80] = {0};
    char value[10] = {0};
    char msgStr[500];
    memset(msgStr, 0, 500);
    char *beca_topic = "thermostat";
    char topicRoot_waeev[60];
    uint8_t MAC_array[6];
    WiFi.macAddress(MAC_array);
    memset(topicRoot_waeev, 0, 60);
    sprintf(topicRoot_waeev, "waeev/%02x%02x%02x%02x%02x%02x/%s", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5], beca_topic);

    snprintf(msgStr, 500, "{\"power\":%d,\"fan\":\"%d\",\"lock\":\"%d\",\"mode\":\"%d\",\"target\":\"%.1f\",\"ambient\":\"%.1f\",\"valve\":\"%d\",\"weekday\":\"%d\",\"time\":\"%.2d:%.2d\"}", power, fanSpeed, lock, mode, targetTemp, roomTemp, valve, week, hour, minu);
    /*sprintf(topic, "%sread/power", topicRoot_waeev);
    sprintf(value, "%d", power);
    mqttclient.publish(topic, value);

    sprintf(topic, "%sread/fan", topicRoot_waeev);
    sprintf(value, "%d", fanSpeed);
    mqttclient.publish(topic, value);

    sprintf(topic, "%sread/mode", topicRoot_waeev);
    itoa(mode, value, 10);
    mqttclient.publish(topic, value);

    sprintf(topic, "%sread/target", topicRoot_waeev);
    sprintf(value, "%.1f", targetTemp);
    mqttclient.publish(topic, value);

    sprintf(topic, "%sread/ambient", topicRoot_waeev);
    sprintf(value, "%.1f", roomTemp);
    mqttclient.publish(topic, value);

    sprintf(topic, "%sread/lock", topicRoot_waeev);
    sprintf(value, "%d", lock);
    mqttclient.publish(topic, value);

    sprintf(topic, "%sread/valve", topicRoot_waeev);
    sprintf(value, "%d", valve);
    mqttclient.publish(topic, value);

    sprintf(topic, "%sread/weekday", topicRoot_waeev);
    sprintf(value, "%d", week);
    mqttclient.publish(topic, value);

    sprintf(topic, "%sread/time", topicRoot_waeev);
    sprintf(value, "%02d:%02d", hour, minu);
    mqttclient.publish(topic, value);*/

    Serial.println(msgStr);
    // Serial.println(F("Beca-MQTT Data sent"));

    mqttclient.publish(topicRoot_waeev, msgStr);
  }
  else
  {
    Serial.println(F("MQTT not connected"));
  }
}

/**
   handle /getParameters route. this route fills the index.html sensors readings parameters like MQ135 sensor, Temperature sensor , light sensor, accelerometer and PIR sensor
   response example {"temp":"24 C","Light":"333 lx","MQ135":"4", "acceleration":"X: -2.43  Y: -6.55  Z: -7.14  m/s^2", "PIR" : "True"}
   T stands for Temperature degree , L stands for Light Level , M stands for MQ135 sensor, A stands for Accelerometer, S stands for sound sensor,
   P stands for PIR sensor, M_C stands for MICS_CO2, M_V stands for MICS_V, B_T stands for BME_Temprature, B_P stands for BME_Pressure,
   B_H stands for BME_Humidity, B_G stands for BME_Gas,  B_A stands for BME_Altitude,and F_P stands for FSP_Pressure
*/

void send_sensors_readings_mqtt()
{
#ifndef wall_sleep
  char Accelerometer[50];
  char PIR_value[10];
  char IONA_value[10];
/*
  Serial.println("send mqtt");
  // sprintf(Accelerometer, "\"X: %.2f Y: %.2f Z: %.2f\"", sensors_reading.acc_x, sensors_reading.acc_y, sensors_reading.acc_z);
  sprintf(Accelerometer, "[%.2f,%.2f,%.2f]", sensors_reading.acc_x, sensors_reading.acc_y, sensors_reading.acc_z);
*/
// DEBUG_PRINT("Acceleration String: ");
// DEBUG_PRINT(Accelerometer);
// DEBUG_PRINT("PIR struct value: ");
// DEBUG_PRINT(sensors_reading.PIR);
#ifdef envs_card
  if (sensors_reading.PIR == 0)
    // sprintf(PIR_value, "\"False\"");
    sprintf(PIR_value, "0");
  else if (sensors_reading.PIR == 1)
    // sprintf(PIR_value, "\"True\"");
    sprintf(PIR_value, "1");
#endif
/** only for ND with analog out
#ifdef wim_ndq_lxx
  if (sensors_reading.IONA == 0)
  {
    sprintf(IONA_value, "\"False\"");
    sprintf(IONA_value, "0");
    DEBUG_PRINTLN(" line 410 ----------------ION Alarm false");
  }
  else if (sensors_reading.IONA == 1)
  {
    // sprintf(PIR_value, "\"True\"");
    DEBUG_PRINTLN(" line 410 ----------------ION Alarm true");
    sprintf(IONA_value, "\"True\"");
    sprintf(IONA_value, "1");
  }
#endif
*/
#endif

  char json[400];

#if defined(ahu_board)
  snprintf(json, 400, "{\"c_i\": %.2f,\"M_C\": %.2f, \"M_V\": %.2f,"
                      "\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f,"
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f,\"c_w\": %.2f, \"F_P\": %d, \"PM1\": %d, \"PM25\": %d, \"PM10\": %d }",
           sensors_reading.bosch_BME_iaq, sensors_reading.MICS_CO2, sensors_reading.MICS_VOC,
           sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq,
           sensors_reading.bosch_BME_co2Equivalent, sensors_reading.bosch_BME_breathVocEquivalent,
           sensors_reading.bosch_BME_WQI, sensors_reading.FSP_Pressure, sensors_reading.pm1,
           sensors_reading.pm25, sensors_reading.pm10);

#elif defined(wall_board)
  snprintf(json, 400, "{\"c_i\": %.2f,\"M_C\": %.2f, \"M_V\": %.2f,"
                      "\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f,"
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f}",
           sensors_reading.bosch_BME_iaq, sensors_reading.MICS_CO2, sensors_reading.MICS_VOC,
           sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure, sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq,
           sensors_reading.bosch_BME_co2Equivalent, sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI);

#elif defined(wim_ion_bmr_l8) || defined(wim_ion_bds_l8) // Ion meter digital or analog
  snprintf(json, 400, "{\"c_i\": %.2f,\"A\": %s, \"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f,\"i_pos\": %d, \"i_neg\": %d }",
           sensors_reading.bosch_BME_iaq, Accelerometer, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI, sensors_reading.ion_pos_avg, sensors_reading.ion_neg_avg);

#elif defined(wim_bdq_lxx) // Ion meter digital or analog
  snprintf(json, 400, "{\"c_i\": %.2f,\"A\": %s, \"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f,\"i_bdpos\": %.2f, \"i_ndneg\": %.2f, \"i_bdtot\": %.2f }",
           sensors_reading.bosch_BME_iaq, Accelerometer, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI, sensors_reading.ion_pos_avg, sensors_reading.ion_neg_avg, sensors_reading.ion_total_avg);

#elif defined(wim_bdq_w24_rb12_test) // Ion meter digital or analog
  snprintf(json, 400, "{\"c_i\": %.2f,\"A\": %s, \"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f,\"i_bdpos\": %.2f, \"i_ndneg\": %.2f, \"i_bdtot\": %.2f }",
           sensors_reading.bosch_BME_iaq, Accelerometer, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI, sensors_reading.ion_pos_avg, sensors_reading.ion_neg_avg, sensors_reading.ion_total_avg);

#elif defined(waeev_envs) // Ion meter digital or analog
  snprintf(json, 400, "{\"c_i\": %.2f,\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f }",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI);

#elif defined(waeev_ifcmu_3f_cs) // Fancoil management unit 3 speed fan with on board kit
  snprintf(json, 400, "{\"c_i\": %.2f,\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f }",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI);

#elif defined(waeev_ifcmu_3f) // Fancoil management unit 3 speed fan
  snprintf(json, 400, "{\"c_i\": %.2f,\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f }",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI);

#elif defined(wim_bd_lxx) // Ion meter digital or analog
  snprintf(json, 400, "{\"c_i\": %.2f, \"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f,\"i_pos\": %d, \"i_neg\": %d }",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI, sensors_reading.ion_pos_avg, sensors_reading.ion_neg_avg);

#elif defined(wim_nd_lxx) // Ion meter digital or analog
  snprintf(json, 400, "{\"c_i\": %.2f, \"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f, \"i_neg\": %d }",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI, sensors_reading.ion_neg_avg);

#elif defined(wim_ndq_lxx)  // Ion meter digital or analog
  snprintf(json, 400, "{\"c_i\": %.2f, \"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f, \"i_ndneg\": %.2f }",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI, sensors_reading.ion_neg_avg);
#elif defined(wll_s_wf_320) // waeev standard

  // DEBUG_PRINTLN("---------- Device Type is: "); DEBUG_PRINTLN(device_config.device_type);
  // DEBUG_PRINTLN(is_first_start);
  snprintf(json, 400, "{\"c_i\": %.2f, "
                      "\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f }",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI);

#elif defined(wtt_s_wf_160) // waeev standard

  // DEBUG_PRINTLN("---------- Device Type is: "); DEBUG_PRINTLN(device_config.device_type);
  // DEBUG_PRINTLN(is_first_start);
  snprintf(json, 400, "{\"c_i\": %.2f, "
                      "\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f, "
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f }",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas,
           sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq, sensors_reading.bosch_BME_co2Equivalent,
           sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI);

#elif defined(wwf_wf) // If only the bosch_BME680 is used
  snprintf(json, 400, "{\"c_i\": %.2f,\"B_T\": %.2f, \"B_P\": %.2f, \"B_H\": %.2f, \"B_G\": %.2f,"
                      "\"c_a\": %.2f, \"c_s\": %.2f, \"c_c\": %.2f, \"c_v\": %.2f, \"c_w\": %.2f}",
           sensors_reading.bosch_BME_iaq, sensors_reading.bosch_BME_Temprature, sensors_reading.bosch_BME_Pressure,
           sensors_reading.bosch_BME_Humidity, sensors_reading.bosch_BME_Gas, sensors_reading.bosch_BME_iaqAccuracy, sensors_reading.bosch_BME_staticIaq,
           sensors_reading.bosch_BME_co2Equivalent, sensors_reading.bosch_BME_breathVocEquivalent, sensors_reading.bosch_BME_WQI);
#endif

  // #endif
  // DEBUG_PRINT(" line 453 ----------------Sending get_sensors_reading");
  DEBUG_PRINTLN(json);
  // send the json
  MQTT_Periodic_sensor("sensors", json);
}

/*
   use the NeoPixelBus library object to start it.
*/
void start_neopixel()
{
#ifdef NEOPIXEL
  // this resets all the neopixels to an off state
  strip.Begin();
  for (int i = 0; i < PixelCount; i++)
  {
    strip.SetPixelColor(0, RgbColor(i, 255, 0));
  }
  strip.Show();
#endif
}

/*
   turn on and off the pixels
*/
void neopixel_loop()
{

#ifdef NEOPIXEL
  // set the colors,
  // if they don't match in order, you need to use NeoGrbFeature feature
  //  strip.SetPixelColor(0, red);
  //  strip.SetPixelColor(1, green);
  //  strip.SetPixelColor(2, blue);
  //  strip.SetPixelColor(3, white);

#ifdef wim_ndq_lxx
  if (sensors_reading.bosch_BME_iaq < 50)
  {
    for (int i = 0; i < PixelCount; i++)
    {
      // strip.SetPixelColor(i, RgbColor(0, 0, 255));
      strip.SetPixelColor(i, RgbColor(0, 0, 255));
    }
  }
  else if (sensors_reading.bosch_BME_iaq > 50 && sensors_reading.bosch_BME_iaq < 100)
  {
    for (int i = 0; i < PixelCount; i++)
    {
      // strip.SetPixelColor(i, RgbColor(255, 255, 0));
      strip.SetPixelColor(i, RgbColor(0, 255, 0));
    }
  }
  else if (sensors_reading.bosch_BME_iaq > 100 && sensors_reading.bosch_BME_iaq < 150)
  {
    for (int i = 0; i < PixelCount; i++)
    {
      // strip.SetPixelColor(i, RgbColor(255, 255, 0));
      strip.SetPixelColor(i, RgbColor(255, 50, 0));
    }
  }

  // else if(sensors_reading.bosch_BME_iaq > 100 && sensors_reading.bosch_BME_iaq<150 )
  // {
  //   for (int i = 0; i < PixelCount; i ++) {
  //     strip.SetPixelColor(i, RgbColor(255,165,0));
  //   }
  // }
  // else if(sensors_reading.bosch_BME_iaq > 150 && sensors_reading.bosch_BME_iaq<200 )
  // {
  //   for (int i = 0; i < PixelCount; i ++) {
  //     strip.SetPixelColor(i, RgbColor(255,0,0));
  //   }
  // }
  else if (sensors_reading.bosch_BME_iaq > 150)
  // else if(sensors_reading.bosch_BME_iaq >   200 )
  {
    for (int i = 0; i < PixelCount; i++)
    {
      strip.SetPixelColor(i, RgbColor(255, 0, 0));
    }
  }

  strip.Show();
#endif

#ifdef wim_ndq_lxx

  // test analog led
  // turn blue on
  /*digitalWrite(led_blue, HIGH);
  digitalWrite(led_yellow, LOW);
  digitalWrite(led_red, LOW);
  digitalWrite(led_clk, HIGH);
  delay(10);
  digitalWrite(led_clk, LOW);
  delay(500);

  digitalWrite(led_blue, LOW);
  digitalWrite(led_yellow, HIGH);
  digitalWrite(led_red, LOW);
  digitalWrite(led_clk, HIGH);
  delay(10);
  digitalWrite(led_clk, LOW);
  delay(500);

  digitalWrite(led_blue, LOW);
  digitalWrite(led_yellow, LOW);
  digitalWrite(led_red, HIGH);
  digitalWrite(led_clk, HIGH);
  delay(10);
  digitalWrite(led_clk, LOW);
  delay(500);
  */

  if (sensors_reading.ion_neg_avg < 20)
  // else if(sensors_reading.bosch_BME_iaq >   200 )
  {
    for (int i = 0; i < PixelCount; i++)
    {
      strip.SetPixelColor(i, RgbColor(255, 50, 0));
      // digitalWrite(led_red, HIGH);  //write 0 or low to led pin
      // digitalWrite(led_yellow, LOW);  //write 0 or low to led pin
    }
  }
  else if (sensors_reading.ion_neg_avg > 20 && sensors_reading.ion_neg_avg < 50)
  {
    for (int i = 0; i < PixelCount; i++)
    {
      strip.SetPixelColor(i, RgbColor(0, 255, 0));
      // digitalWrite(led_yellow, HIGH);  //write 0 or low to led pin
      // digitalWrite(led_red, LOW);  //write 0 or low to led pin
    }
  }
  else if (sensors_reading.ion_neg_avg > 50)
  {
    for (int i = 0; i < PixelCount; i++)
    {
      strip.SetPixelColor(i, RgbColor(0, 0, 255));
      // digitalWrite(led_yellow, HIGH);  //write 0 or low to led pin
      // digitalWrite(led_red, LOW);  //write 0 or low to led pin
    }
  }
  strip.Show();
#endif

#ifdef wim_bdq_w24_rb12_test

  if (sensors_reading.ion_total_avg < 5)
  // else if(sensors_reading.bosch_BME_iaq >   200 )
  {
    for (int i = 0; i < PixelCount; i++)
    {
      strip.SetPixelColor(i, RgbColor(255, 50, 0));
      // digitalWrite(led_red, HIGH);  //write 0 or low to led pin
      // digitalWrite(led_yellow, LOW);  //write 0 or low to led pin
    }
  }
  else if (sensors_reading.ion_total_avg > 5 && sensors_reading.ion_total_avg < 15)
  {
    for (int i = 0; i < PixelCount; i++)
    {
      strip.SetPixelColor(i, RgbColor(0, 255, 0));
      // digitalWrite(led_yellow, HIGH);  //write 0 or low to led pin
      // digitalWrite(led_red, LOW);  //write 0 or low to led pin
    }
  }
  else if (sensors_reading.ion_total_avg > 15)
  {
    for (int i = 0; i < PixelCount; i++)
    {
      strip.SetPixelColor(i, RgbColor(0, 0, 255));
      // digitalWrite(led_yellow, HIGH);  //write 0 or low to led pin
      // digitalWrite(led_red, LOW);  //write 0 or low to led pin
    }
  }
  strip.Show();
#endif

#endif
}

uint32_t wifi_try_time = 0;
/*Reconnect to wifi after about 18 seconds from down to reporting WL_CONNECTED change,
  this gives the DHCP server time to release the IP for a reliable re connect later.*/
void reconnect_wifi()
{
  // wifi down, reconnect here
  WiFi.begin();
  wifi_try_time = millis();
  int WLcount = 0;
  // while (WiFi.status() != WL_CONNECTED && WLcount < 200 )
  while (WiFi.status() != WL_CONNECTED && ((millis() - wifi_try_time) < 20000) /*  WLcount < 200*/)
  {
#ifndef wall_sleep
    DEBUG_PRINTLN("---------- call loop without wifi line 958----------");
    loop_without_wifi();
#endif
    // delay( 100 );
    //    Serial.printf(".");
    //    if (UpCount >= 60)  // just keep terminal from scrolling sideways
    //    {
    //       UpCount = 0;
    //       Serial.printf("\n");
    //    }
    //    ++UpCount;
    // ++WLcount;
    if (!digitalRead(onDemandPin))
    {
      delay(500);
      ESP.restart();
      delay(5000);
    }
  }
}

#ifdef wall_sleep
// if(device_config.device_type == wall_sleep){
bool send_data = false;
/**
  function to save a flag if it's the first time to use the EEPROM.
*/
void save_sleep_flag(uint8_t sleep_flag)
{
  EEPROM.begin(512);
  EEPROM.put(0, sleep_flag);
  EEPROM.commit();
  DEBUG_PRINTLN("---------- Save the flag to EEPROM ----------");
}

/**
  function to read the value of the flag to know if it's the first time
  to use the EEPROM or not.
  @param return the saved value of the flag.
*/
uint8_t read_sleep_flag()
{
  uint8_t sleep_flag = 0;
  EEPROM.begin(512);
  EEPROM.get(0, sleep_flag);
  return sleep_flag;
}
uint8_t check_sleep_flag()
{
  uint8_t flag = read_sleep_flag();
  uint8_t l_send_data = false;

  // rubbish
  if (flag > 2)
  {
    flag = 0;
  }
  else if (flag == 2)
  {
    l_send_data = 1;
    flag = 0;
  }
  else
    flag++;
  save_sleep_flag(flag);
  return l_send_data;
}
/*Function to get time stamp to calc sleep time*/
int64_t GetTimestamp()
{
  struct timeval tv;
  gettimeofday(&tv, NULL);
  return (tv.tv_sec * 1000LL + (tv.tv_usec / 1000LL));
  //  return(TIME_TO_SLEEP * uS_TO_S_FACTOR);
}
//}
#endif

#ifdef modbus_rtu
// if(device_config.device_type == ahu_board){
void init_modbusrtu(void)
{
  Serial.println();
  Serial.println("modbus rtu");
  Serial.println(system_settings.baud_rate);
  Serial.println(system_settings.parity);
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
  // Serial2.begin(system_settings.baud_rate, c_parity, MODBUS_RTU_RX, MODBUS_RTU_TX);
  //  Serial2.begin(9600, c_parity, MODBUS_RTU_RX, MODBUS_RTU_TX);
  // Serial1.begin(system_settings.baud_rate, c_parity, MODBUS_RTU_RX, MODBUS_RTU_TX);
  // mb_rtu.begin(&Serial1, 23);
  // mb_rtu.slave(system_settings.slave_id);
  // modbus_add_success_rtu = mb_rtu.addHreg(0, 0, 60); // changed from 46 to 60
  Serial1.begin(system_settings.baud_rate, c_parity, MODBUS_RTU_RX, MODBUS_RTU_TX);
  beca.begin(SLAVE_ID, Serial1);
}
//}
#endif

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

void setup()
{
  btStop();
  // sets hw led and switch off
#ifdef wim_bdq_w24_rb12_test
  pinMode(led_red, OUTPUT);
  pinMode(led_blue, OUTPUT);
  pinMode(led_green, OUTPUT);
  digitalWrite(led_red, HIGH);
  digitalWrite(led_blue, HIGH);
  digitalWrite(led_green, HIGH);
#endif
  pinMode(MAX485_RE_NEG, OUTPUT);
  pinMode(MAX485_DE, OUTPUT);
  digitalWrite(MAX485_RE_NEG, 0);
  digitalWrite(MAX485_DE, 0);
  Heltec.VextON();

#ifdef DEBUG /* initialize serial console output when in debug mode */
  Serial.begin(115200);
  Serial.println("Start serial");
#endif

  mcu_init();
  /*
  pinMode(4,OUTPUT);
  digitalWrite(4, HIGH); // switch on sensors 5V power
  //digitalWrite(21, LOW); //Switch on Vext3V
  */

  sensors_init();

  adcInIt();

#ifndef wall_sleep
  initSPIFFS();

  // EEPROM.put(addr_validity, 0);
  // EEPROM.commit();

  uint8_t val = 0;
  EEPROM.get(addr_validity, val);
  EEPROM.get(addr_mqttPort, system_settings.mqtt_port);
  if (val == 5 && system_settings.mqtt_port < 65535)
  {
    memset(system_settings.mqtt_hostname, '\0', sizeof(system_settings.mqtt_hostname));
    memset(system_settings.username, '\0', sizeof(system_settings.username));
    memset(system_settings.password, '\0', sizeof(system_settings.password));
    EEPROM.get(addr_mqttBroker, system_settings.mqtt_hostname);
    EEPROM.get(addr_mqttUsername, system_settings.username);
    EEPROM.get(addr_mqttPass, system_settings.password);
    EEPROM.get(addr_mqttPort, system_settings.mqtt_port);
    EEPROM.get(addr_deepSleepEn, deepSleepEnb);
    EEPROM.get(addr_deepSleepTime, deepSleepTime);
    EEPROM.get(addr_loraPcktSleepCnt, loraPcktSleepCnt);
    EEPROM.get(addr_dataSendInt, dataSendInterval);
    EEPROM.get(addr_mqttLoraToggle, mqttLoraToggle);
    EEPROM.get(addr_otaManual, otaManual);
    EEPROM.get(addr_otaUrl, otaUrl);
    Serial.println(EEPROM.get(addr_mqttPort, system_settings.mqtt_port));
    Serial.println(String(system_settings.mqtt_hostname) + ',' + String(system_settings.mqtt_port) + ',' + String(system_settings.username) + ',' + String(system_settings.password));
  }
  else
  {
    memset(system_settings.mqtt_hostname, '\0', sizeof(system_settings.mqtt_hostname));
    memset(system_settings.username, '\0', sizeof(system_settings.username));
    memset(system_settings.password, '\0', sizeof(system_settings.password));
    strcpy(system_settings.mqtt_hostname, MQTT_BROKER);
    strcpy(system_settings.username, MQTT_USERNAME);
    strcpy(system_settings.password, MQTT_PASS);
    system_settings.mqtt_port = MQTT_PORT;
    EEPROM.put(addr_mqttBroker, system_settings.mqtt_hostname);
    EEPROM.put(addr_mqttUsername, system_settings.username);
    EEPROM.put(addr_mqttPass, system_settings.password);
    EEPROM.put(addr_mqttPort, system_settings.mqtt_port);
    deepSleepEnb = 0;
    deepSleepTime = 5;
    loraPcktSleepCnt = 0;
    dataSendInterval = 30;
    mqttLoraToggle = 0;
    otaManual = 0;
    strcpy(otaUrl, "https://otas.waeevcontrol.com");

    EEPROM.put(addr_deepSleepEn, deepSleepEnb);
    EEPROM.put(addr_deepSleepTime, deepSleepTime);
    EEPROM.put(addr_loraPcktSleepCnt, loraPcktSleepCnt);
    EEPROM.put(addr_dataSendInt, dataSendInterval);
    EEPROM.put(addr_mqttLoraToggle, mqttLoraToggle);
    EEPROM.put(addr_otaManual, otaManual);
    EEPROM.put(addr_otaUrl, otaUrl);
    EEPROM.put(addr_validity, 5);
    EEPROM.commit();
    Serial.println("Not Valid MQTT Para from EEPROM");
  }

  Serial.print("SleepEnb:" + String(deepSleepEnb));
  Serial.print(",SleepTime:" + String(deepSleepTime));
  Serial.println(",SleepCnt:" + String(loraPcktSleepCnt));
  Serial.println("Data Send Int:" + String(dataSendInterval));
  Serial.println("MTT/LORA Toggle:" + String(mqttLoraToggle));
  Serial.println("OTA Manual:" + String(otaManual));
  Serial.println("OTA URL:" + String(otaUrl));
#endif

#ifdef wall_sleep
  /* read battery setup */
  // analogSetClockDiv(255); // 1338mS
  analogSetCycles(8);                                // Set number of cycles per sample, default is 8 and provides an optimal result, range is 1 - 255
  analogSetSamples(1);                               // Set number of samples in the range, default is 1, it has an effect on sensitivity has been multiplied
  analogSetClockDiv(1);                              // Set the divider for the ADC clock, default is 1, range is 1 - 255
  analogSetAttenuation(ADC_11db);                    // Sets the input attenuation for ALL ADC inputs, default is ADC_11db, range is ADC_0db, ADC_2_5db, ADC_6db, ADC_11db
  analogSetPinAttenuation(batt_level_pin, ADC_11db); // Sets the input attenuation, default is ADC_11db, range is ADC_0db, ADC_2_5db, ADC_6db, ADC_11db
  // analogSetPinAttenuation(37, ADC_11db);
  //  ADC_0db provides no attenuation so IN/OUT = 1 / 1 an input of 3 volts remains at 3 volts before ADC measurement
  //  ADC_2_5db provides an attenuation so that IN/OUT = 1 / 1.34 an input of 3 volts is reduced to 2.238 volts before ADC measurement
  //  ADC_6db provides an attenuation so that IN/OUT = 1 / 2 an input of 3 volts is reduced to 1.500 volts before ADC measurement
  //  ADC_11db provides an attenuation so that IN/OUT = 1 / 3.6 an input of 3 volts is reduced to 0.833 volts before ADC measurement
  //    adcAttachPin(VP);                     // Attach a pin to ADC (also clears any other analog mode that could be on), returns TRUE/FALSE result
  //    adcStart(VP);                         // Starts an ADC conversion on attached pin's bus
  //    adcBusy(VP);                          // Check if conversion on the pin's ADC bus is currently running, returns TRUE/FALSE result
  //    adcEnd(VP);

  adcAttachPin(battery_pin);

  send_data = check_sleep_flag();
  /* if data are not to be sent, deactivate wifi, otherwise activate in station mode */
  if (!send_data)
  {
    WiFi.mode(WIFI_OFF);
  }
  else
  {
    WiFi.mode(WIFI_STA);
  }
#endif

#ifndef wall_sleep
  if (system_settings.use_wifi)
  {
    WiFi.mode(WIFI_STA);
  }
#endif

  WiFiManagerSetup();

#ifdef wall_sleep
  iaqSensor.setConfig(bsec_config_iaq);
  if (!checkIaqSensorStatus())
  {
    return;
  }
#else

#ifdef fan_drive
  // DEBUG_PRINTLN("---------- Start Modbus Local Loop ----------");
  fan_drive_init();
#endif

#ifdef NEOPIXEL
  start_neopixel();
#endif
  if (system_settings.use_wifi)
  {
    webserver_init();
    construct_status_topic();
  }

  // give initial zero value for sub_topic to check that it is not empty
  // after reading values from fs so that when connect to mqtt and subscribe to sub_topic if still zero --> stop subscribe
  //  system_settings.sub_topic[0] = 0;
  // same for publish
  //  system_settings.status_topic[0] = 0;

#ifdef modbus_rtu
  beca.preTransmission(preTransmission);
  beca.postTransmission(postTransmission);
  init_modbusrtu();
#endif

#endif // wall_sleep

#ifdef wall_sleep
  // if(device_config.device_type == wall_sleep){
  if (send_data)
  {
    //}
#endif

    // #ifndef wall_sleep
    //  if(device_config.device_type != wall_sleep){

    startup_message = true;
    //}
    // #endif
    if (system_settings.use_wifi)
    {
      /*memset(system_settings.mqtt_hostname, '\0', sizeof(system_settings.mqtt_hostname));
      memset(system_settings.username, '\0', sizeof(system_settings.username));
      memset(system_settings.password, '\0', sizeof(system_settings.password));
      strcpy(system_settings.mqtt_hostname, MQTT_BROKER);
      strcpy(system_settings.username, MQTT_USERNAME);
      strcpy(system_settings.password, MQTT_PASS);
      system_settings.mqtt_port = MQTT_PORT;*/

      if (mqttLoraToggle == 0 || mqttLoraToggle == 2)
      {
        Serial.print("MQTT Para:" + String(system_settings.mqtt_hostname) + ":" + String(system_settings.mqtt_port) + "," + String(system_settings.username) + "," + String(system_settings.password));
        // Serial.println(system_settings.mqtt_hostname);
        // Serial.println(system_settings.username);
        // Serial.println(system_settings.password);
        MQTT_init();
        reconnect();
      }
    }

#ifdef wall_sleep
    // if(device_config.device_type == wall_sleep){
  }
  //}
#endif
  //  watchdog_init();

#ifdef wall_sleep
  // if(device_config.device_type == wall_sleep){
  if (send_data)
  {
    if (WiFi.status() == WL_CONNECTED)
    {
      fw_update_periodic_handler();
    }
  }
  iaqSensor.run(GetTimestamp());
  if (send_data)
  {
    sensors_reading.bosch_BME_Temprature = iaqSensor.temperature;
    sensors_reading.bosch_BME_Pressure = iaqSensor.pressure;
    sensors_reading.bosch_BME_Humidity = iaqSensor.humidity;
    sensors_reading.bosch_BME_Gas = iaqSensor.gasResistance;
    sensors_reading.bosch_BME_iaq = iaqSensor.iaq;
    sensors_reading.bosch_BME_iaqAccuracy = iaqSensor.iaqAccuracy;
    sensors_reading.bosch_BME_staticIaq = iaqSensor.staticIaq;
    sensors_reading.bosch_BME_co2Equivalent = iaqSensor.co2Equivalent;
    sensors_reading.bosch_BME_breathVocEquivalent = iaqSensor.breathVocEquivalent;

    calculate_wqi();
    if (WiFi.status() == WL_CONNECTED)
    {
      mqttclient.loop();
      send_sensors_readings_mqtt();
      for (int i = 0; i < 10; i++)
      {
        mqttclient.loop(); // Ensure we've sent & received everything
        delay(100);
      }
    }
  }
  sensor_state_time = GetTimestamp();
  iaqSensor.getState(sensor_state);
  checkIaqSensorStatus();
  uint64_t time_us = ((iaqSensor.nextCall - GetTimestamp()) * 1000) - esp_timer_get_time();
//}
#endif // wall_sleep

// lora
#ifdef lora
#ifdef C_LORA
#ifdef VCC_ENABLE
  // For Pinoccio Scout boards
  pinMode(VCC_ENABLE, OUTPUT);
  digitalWrite(VCC_ENABLE, HIGH);
  delay(1000);
#endif
  // LMIC init
  os_init();
  // Reset the MAC state. Session and pending data transfers will be discarded.
  LMIC_reset();
  // Start job (sending automatically starts OTAA too)
  do_send(&sendjob);
#endif
#endif // lora

// beelan lora
#ifdef lora_beelan
#ifdef C_LORA

  // sets deveui and appkey to device mac address
  char deveui_mac[60];
  char appeui_mac[60];
  char appkey_mac[60];
  uint8_t MAC_array[6];
  WiFi.macAddress(MAC_array);
  // memset(topicRoot_waeev, 0, 60);
  sprintf(deveui_mac, "0000%02x%02x%02x%02x%02x%02x", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);
  sprintf(appeui_mac, "0000%02x%02x%02x%02x%02x%02x", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);
  sprintf(appkey_mac, "00000000000000000000%02x%02x%02x%02x%02x%02x", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);

  Serial.println("deveui is:");
  Serial.println(deveui_mac);
  Serial.println("appeui is:");
  Serial.println(appeui_mac);
  Serial.println("appkey is:");
  Serial.println(appkey_mac);

  strcpy(system_settings.devEui, deveui_mac);
  strcpy(system_settings.appEui, appeui_mac);
  strcpy(system_settings.appKey, appkey_mac);

  if (mqttLoraToggle == 0 || mqttLoraToggle == 1)
  {
    lora_init();
  }
#endif
#endif // beelan lora

#ifdef arduino_ota
  ArduinoOTA.onStart([]() {
    String type;
    if (ArduinoOTA.getCommand() == U_FLASH)
      type = "sketch";
    else // U_SPIFFS
      type = "filesystem";

    // NOTE: if updating SPIFFS this would be the place to unmount SPIFFS using SPIFFS.end()
    // Serial.println("Start updating " + type); })
      .onEnd([]()
             {
    // Serial.println("\nEnd"); })
      .onProgress([](unsigned int progress, unsigned int total)
                  {
        // Serial.printf("Progress: %u%%\r", (progress / (total / 100))); })
        .onError([](ota_error_t error)
                 {
      //Serial.printf("Error[%u]: ", error);
      if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
      else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
      else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
      else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
      else if (error == OTA_END_ERROR) Serial.println("End Failed"); });

        ArduinoOTA.begin();
#endif

        if (deepSleepEnb)
        {
// From loop
#ifdef arduino_ota
          if (!otaManual)
            ArduinoOTA.handle();
#endif

// lora
#ifdef lora
#ifdef C_LORA
          os_runloop_once();
#endif
#endif

#ifndef wall_sleep
#ifndef waeev_ifcmu_3f
          if (!digitalRead(onDemandPin))
          {
            Serial.print("OnDemand Pin: ");
            Serial.println(digitalRead(onDemandPin));
            delay(500);

            // reset and try again, or maybe put it to deep sleep
            ESP.restart();
            delay(5000);
          }
#endif

          // if wifi connected checks fw update. the fw update is checked every 15 minutes actually
          if (system_settings.use_wifi)
          {
            if (WiFi.status() == WL_CONNECTED)
            {
              if (!otaManual)
                fw_update_periodic_handler();
            }
            else
            {
              Serial.println("No WiFi");
            }
          }

          /* this section is always executed also with wifi active - the loop without wifi run the Sensors read loop section */
          sensors_time = 0;
          loop_without_wifi();

          // if wifi is active then read sensor and beca; send data via MQTT
          if (system_settings.use_wifi)
          {
            if (WiFi.status() == WL_CONNECTED)
            {
              uint8_t res = readBecaData();
              if (mqttLoraToggle == 0 || mqttLoraToggle == 2)
              {
                // Check MQTT Connection
                if (!mqttclient.connected())
                {
                  reconnect();
                }
                Serial.println("Sending Sensor Data");
                send_sensors_readings_mqtt();
                Serial.println("Sending Beca Data");
                if (res == 0)
                {
                  sendBecaDataMqtt();
                }
                else
                {
                  sendModbusError(res);
                }
              }
            }
            else
            {
              Serial.println("No WiFi");
            }
          }
#endif

// beelan lora
#ifdef lora_beelan
#ifdef C_LORA
          if (mqttLoraToggle == 0 || mqttLoraToggle == 1)
          {
            sendLoraPacket(0);
            sendLoraPacket(2);
            loraPcktSleepCnt++;
            if (loraPcktSleepCnt > 3)
            {
              sendLoraPacket(1);
              sendLoraPacket(3);
              loraPcktSleepCnt = 0;
            }
            EEPROM.put(addr_loraPcktSleepCnt, loraPcktSleepCnt);
            EEPROM.commit();
          }
#endif
#endif // beelan lora

          uint32_t holdTime = millis();
          Serial.println("Checking incoming Command");
          while (millis() - holdTime < 10000)
          {
            if (mqttLoraToggle == 0 || mqttLoraToggle == 2)
              mqttclient.loop();
            if (mqttLoraToggle == 0 || mqttLoraToggle == 1)
              lora_handle();
          }

          Heltec.VextOFF();
          delay(500);

          // Start Deep Sleep
          Serial.println("Starting Sleep-" + String(deepSleepTime));
          esp_sleep_enable_timer_wakeup(deepSleepTime * 1000000);
          esp_deep_sleep_start();
        }  
}

void loop()
{
      // loop frequency id driven by
      /*Serial.println("Line 1092 ------------ starting AP mode....:");
      Serial.println("OnDemand Pin value:  ");
      Serial.print(digitalRead(onDemandPin));*/

      /*DEBUG_PRINTLN("---------- line 1105 Start Main Loop ----------");
      Serial.println("OnDemand Pin value:  ");
      Serial.print(digitalRead(onDemandPin));*/

#ifdef arduino_ota
        if (!otaManual)
          ArduinoOTA.handle();
#endif

// lora
#ifdef lora
#ifdef C_LORA
        os_runloop_once();
#endif
#endif

        if (reset_flag == true)
        {
          Serial.print("reset_flag is true");
          delay(2000);
          ESP.restart();
        }

#ifndef wall_sleep
#ifndef waeev_ifcmu_3f
        if (!digitalRead(onDemandPin))
        {
          Serial.print("OnDemand Pin: ");
          Serial.println(digitalRead(onDemandPin));
          delay(500);

          // reset and try again, or maybe put it to deep sleep
          ESP.restart();
          delay(5000);
        }
#endif

        // if wifi connected checks fw update. the fw update is checked every 15 minutes actually
        if (system_settings.use_wifi)
        {
          if (WiFi.status() == WL_CONNECTED)
          {
            if (!otaManual)
              fw_update_periodic_handler();
          }
          else
          {
            Serial.print("\r\n no WiFi");
            reconnect_wifi();
          }
        }

        /* this section is always executed also with wifi active - the loop without wifi run the Sensors read loop section */
        loop_without_wifi();

        // if wifi is active this section Send periodically acquired data to mqtt
        if (system_settings.use_wifi)
        /* interval time set to WAEEVCONTROL_UPDATE_INTERVAL (see main.h) msec - 5 minutes formula: msec = minutes * 60000 */
        {
          if (millis() - send_time > dataSendMs)
          {
            Serial.println(WiFi.localIP());
            uint8_t res = readBecaData();
            if (WiFi.status() == WL_CONNECTED)
            {
              if (mqttLoraToggle == 0 || mqttLoraToggle == 2)
              {
                Serial.println("Sending Status MSG");
                MQTT_Periodic_status();
                // DEBUG_PRINTLN("---------- Line 937 Send mqtt sensors readings");
                Serial.println("Sending Sensor Data");
                send_sensors_readings_mqtt();
                Serial.println("Sending Beca Data");
                if (res == 0)
                {
                  sendBecaDataMqtt();
                }
                else
                {
                  sendModbusError(res);
                }
              }
            }
            else
              reconnect_wifi();
            // DEBUG_PRINTLN("---------- Reconnect Wifi Line 908----------");
            // DEBUG_PRINTLN("---------- Line 943 Relay State:  ");
            // DEBUG_PRINTLN(relay_state);
            //        WiFi.reconnect();
            //    Serial.println("Sensors readings has sent to mqtt topics");
            send_time = millis();
          }

          // if wifi is active and mqtt disconneted
          if (millis() - reconnect_time > 10000)
          {
            if (WiFi.status() == WL_CONNECTED)
              /* if wifi is ok checks MQTT status and in case reconnects */
              MQTT_loop();
            else
              reconnect_wifi();
            //  WiFi.reconnect();
            reconnect_time = millis();
          }

#ifdef lora_beelan
#ifdef C_LORA
          if (millis() - loraReconnect_time > (uint32_t)300000)
          {
            loraReconnect_time = millis();
            if (!loraConnected)
            {
              lora_init();
            }
          }
#endif
#endif

          // DEBUG_PRINTLN("---------- Line 965 mb.Task executed  ");
          // Serial.println(digitalRead(onDemandPin));
          // DEBUG_PRINTLN("---------- Line 930 mb.Task Relay State:  ");
          // DEBUG_PRINTLN(relay_state);
          // Attach ledPin to LED_COIL register
          // DEBUG_PRINTLN("---------- Line 933 mb.coil:  ");
          // DEBUG_PRINTLN(mb.Coil(LED_COIL));
          // DEBUG_PRINTLN("---------- Is first start:  ");
          // DEBUG_PRINTLN(is_first_start);
        }
        // DEBUG_PRINTLN("---------- Line 944 Relay State:  ");
        // DEBUG_PRINTLN(relay_state);

        if (system_settings.use_wifi)
        {
          if (WiFi.status() == WL_CONNECTED)
          {
            // Serial.println("M-Loop");
            mqttclient.loop();
          }
          else
            reconnect_wifi();
        }
#endif

// beelan lora
#ifdef lora_beelan
#ifdef C_LORA
        // DEBUG_PRINTLN("---------- line 997 Lora Handle ----------");
        if (mqttLoraToggle == 0 || mqttLoraToggle == 1)
          lora_handle();
#endif
#endif // beelan lora
}

void loop_without_wifi(void)
{
      // DEBUG_PRINTLN("---------- Line 968 Start Loop without wifi ---------------");
      // DEBUG_PRINTLN("---------- Is first start:  ");
      // DEBUG_PRINTLN(is_first_start);

#ifdef fan_drive
        /* function to check if it is first startup. if it is the first one it set unit to fan speed level
        50 (out of 60) and rele on. the relay state and fan speed is set via remote mqtt command if wifi is enabled*/

        if (is_first_start != 1)
        {
          // DEBUG_PRINTLN("---------- Line 977 fan drive init Relay State:  ");
          // DEBUG_PRINTLN(relay_state);
          is_first_start = 1;
          control(50);
          // DEBUG_PRINTLN("---------- Line 982 Control 50 Relay State:  ");
          // DEBUG_PRINTLN(relay_state);
          control_status(35);
          control_startup(35);
          // DEBUG_PRINTLN("---------- Is first start:  ");
          // DEBUG_PRINTLN(is_first_start);
        }
#endif

        /* loop to read the active sensors set every 1000 msec*/
        if (millis() - sensors_time > 10000)
        {
          readSensors();
          sensors_time = millis();
        }
#ifdef envs_card
        /*pir  sensor read every cycle */
        read_pri_sensor();
#endif

        /* loop to update modbus data every MODBUS_UPDATE_INTERVAL (see main.h) msec*/
        /*if (millis() - modbus_timer > MODBUS_UPDATE_INTERVAL)
        {
          modbus_timer = millis();
          // DEBUG_PRINTLN("---------- Line 1108  Loop Updating Modbus register ");
          // Serial.println("updating modbus registers ");
          // Serial.println(digitalRead(onDemandPin));
          if(system_settings.use_wifi)
          {
            Serial.println(WiFi.localIP());
          }
          // Serial.println(digitalRead(onDemandPin));
          if (modbus_add_success || modbus_add_success_rtu)
          {
            mb_update_registers();
            // Serial.println(digitalRead(onDemandPin));
            // DEBUG_PRINTLN("---------- mb Update registers Line 1119 Relay State:  ");
            // DEBUG_PRINTLN(relay_state);
          }
          else
            Serial.println("testing tcp/rtu update failure..");
        }*/

        // DEBUG_PRINTLN("---------- Relay handle line 1086----------");
        relay_handle();
        // DEBUG_PRINTLN("---------- Line 1088 Relay State:  ");
        // DEBUG_PRINTLN(relay_state);
}

void updateDeepSleepMode(uint8_t sleepMode)
{
        deepSleepEnb = sleepMode;
        EEPROM.put(addr_deepSleepEn, sleepMode);
        EEPROM.commit();
        Serial.println("Restarting ESP32");
        delay(2000);
        ESP.restart();
}

void updateDeepSleepTime(uint8_t sleepTime)
{
        deepSleepTime = sleepTime;
        EEPROM.put(addr_deepSleepTime, deepSleepTime);
        EEPROM.commit();
}

void updateMqttBroker(char *str)
{
        memset(system_settings.mqtt_hostname, '\0', sizeof(system_settings.mqtt_hostname));
        strcpy(system_settings.mqtt_hostname, str);
        EEPROM.put(addr_validity, 5);
        EEPROM.put(addr_mqttBroker, system_settings.mqtt_hostname);
        EEPROM.commit();
        Serial.println("MQTT Hostname Updated");
        mqttclient.disconnect();
}

void updateMqttUsername(char *str)
{
        memset(system_settings.username, '\0', sizeof(system_settings.username));
        strcpy(system_settings.username, str);
        EEPROM.put(addr_validity, 5);
        EEPROM.put(addr_mqttUsername, system_settings.username);
        EEPROM.commit();
        Serial.println("MQTT Username Updated");
        mqttclient.disconnect();
}

void updateMqttPass(char *str)
{
        memset(system_settings.password, '\0', sizeof(system_settings.password));
        strcpy(system_settings.password, str);
        EEPROM.put(addr_validity, 5);
        EEPROM.put(addr_mqttPass, system_settings.password);
        EEPROM.commit();
        Serial.println("MQTT Password Updated");
        mqttclient.disconnect();
}

void updateMqttPort(uint32_t port)
{
        system_settings.mqtt_port = port;
        EEPROM.put(addr_validity, 5);
        EEPROM.put(addr_mqttPort, system_settings.mqtt_port);
        EEPROM.commit();
        Serial.println("MQTT Port Updated");
        mqttclient.disconnect();
}

void updateDataSendInt(uint16_t interval)
{
        dataSendInterval = interval;
        dataSendMs = dataSendInterval * 1000;
        EEPROM.put(addr_dataSendInt, dataSendInterval);
        EEPROM.commit();
        Serial.println("Data Send Interval Updated");  
}

void updateMqttLoraToggle(uint8_t toggle)
{
        mqttLoraToggle = toggle;
        EEPROM.put(addr_mqttLoraToggle, mqttLoraToggle);
        EEPROM.commit();
        Serial.println("MQTT/LORA Toggle Updated");
}
void updateOtaManual(uint8_t manual)
{
        otaManual = manual;
        EEPROM.put(addr_otaManual, otaManual);
        EEPROM.commit();
        Serial.println("OTA Manual Updated");
}
void updateOtaUrl(char *url)
{
        memset(otaUrl, '\0', sizeof(otaUrl));
        strcpy(otaUrl, url);
        EEPROM.put(addr_otaUrl, otaUrl);
        EEPROM.commit();
        Serial.println("OTA URL Updated");
}

void readSensors(void)
{
// DEBUG_PRINTLN("---------- Line 1029  Loop reading Sensors data ");
// Serial.println(digitalRead(onDemandPin));
#ifdef BMP_180
        read_bmp_temp_sensor();
#endif
#ifdef mq135
        read_co2_by_mq135();
#endif
#ifdef bosch_BME680
        read_bosch_BME680_sensor();
#endif
#ifdef BH_1750
        read_lux();
#endif
#ifdef ADXL
        read_acceleration();
#endif
#ifdef AUDIO
        read_sound_sensor();
#endif
#ifdef fan_drive
        goStraight();
        // DEBUG_PRINTLN("---------- Line 997 Relay State:  ");
        // DEBUG_PRINTLN(relay_state);
#endif
#ifdef MICS
        read_MICS_sensor();
#endif
#ifdef BME680
        read_BME680_sensor();
#endif
#ifdef FSP
        read_FSP_sensor();
#endif
#ifdef TSL2591
        simpleRead();
        //    advancedRead();
#endif
#ifdef TSL2561
        tsl2561_read();
        //    advancedRead();
#endif
#ifdef NEOPIXEL
        neopixel_loop();
#endif
#ifdef PM
        read_pm_sensor();
#endif
#ifdef wim_ion_bmr_l8
        read_ionizer();
        // Serial.println(digitalRead(onDemandPin));
#endif
#ifdef wim_ion_bds_l8
        read_ionizer_analog();
        // Serial.println(digitalRead(onDemandPin));
#endif
#ifdef wim_bdq_lxx
        read_ionizer_analog();
#endif
#ifdef wim_bdq_w24_rb12_test
        read_ionizer_analog();
#endif
#ifdef wim_nd_lxx
        read_ionizer_analog();
        read_ion_alr();
        // Serial.println(digitalRead(onDemandPin));
#endif
#ifdef wim_ndq_lxx
        read_ionizer_analog();
        read_ion_alr();
        // Serial.println(digitalRead(onDemandPin));
#endif
}
