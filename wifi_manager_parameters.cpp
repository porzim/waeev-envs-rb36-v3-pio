/****************************************************************************************
 * FileName   :  wifi_manager_parameters.cpp
 * Author     : Hadron Solutions S.r.l.s.
 * Created on : Aug 11, 2020
 * Description: the source file to use wifi_manager parameters with SPIFFS
 ****************************************************************************************/

/*************************************** includes ***************************************/
#include <SPIFFS.h>      /* library to read and save FS parameters */
#include "WiFiManager.h" /* https://github.com/zhouhan0126/WIFIMANAGER-ESP32 */
#include "ArduinoJson.h"
#include "wifi_manager_parameters.h"
#include "main.h"
#include "fsparameter.h"
#include "MQTT.h"
#include <EEPROM.h>

#ifdef wall_sleep
extern uint8_t send_data;
#endif

extern uint addr;
extern struct devices device_config;

/*********************************** global variables ***********************************/
/* define your default values here, if there are different values in config.json,
 *  they are overwritten */
#ifdef ahu_board
char mqtt_server[40] = "";
char mqtt_port[4];
char user_name[20] = "";
char user_password[20] = "";
#endif
char baud_rate[6] = "";
char parity[10] = "";
char slave_id[2] = "";
#ifdef lora_beelan
char use_wifi[2] = "";
#endif
bool shouldSaveConfig = false; /* flag for saving data */

#ifdef lora_beelan
extern uint8_t devEui[30];
extern uint8_t appEui[30];
extern uint8_t appKey[40];
#endif

static int wifi_connect_retry;
extern struct settings system_settings;

/********************************* global class objects *********************************/

// Custom wifi manager parameters
WiFiManager wifiManager;            // global wm instance
#ifdef modbus_rtu                   // changed from ahu_board to modbus_rtu for ion meter specs
WiFiManagerParameter custom_parity; // global param ( for non blocking w params )
WiFiManagerParameter custom_baud_rate;
#endif
#ifdef lora_beelan
WiFiManagerParameter custom_use_wifi;
#endif

#ifdef ahu_board
WiFiManagerParameter custom_mqtt_server("server", "mqtt server", mqtt_server, 40);
WiFiManagerParameter custom_mqtt_port("port", "mqtt port", mqtt_port, 4);
WiFiManagerParameter custom_user_name("user_name", "user name", user_name, 20);
WiFiManagerParameter custom_user_password("user_password", "user password", user_password, 20);
#endif

#ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
WiFiManagerParameter custom_slave_id("slave_id", "slave ID", slave_id, 2);
#endif

#ifdef lora_beelan
WiFiManagerParameter custom_devEui("devEui", "dev Eui", (char*)devEui, 30);
WiFiManagerParameter custom_appEui("appEui", "app Eui", (char*)appEui, 30);
WiFiManagerParameter custom_appKey("appKey", "app Key", (char*)appKey, 40);
#endif

/********************************* function definitions *********************************/

/*
 * Get the custom html parameter and return it's value
 * @param custom html parameter name
 */
String getParam(String name)
{
  // read parameter from server, for customhmtl input
  String value;
  if (wifiManager.server->hasArg(name))
  {
    value = wifiManager.server->arg(name);
  }
  return value;
}

/*
 * Use getParam function to save the value in char[] parameter to save to settings.
 */
void saveParamCallback()
{
  Serial.println("[CALLBACK] saveParamCallback fired");
#ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
  strcpy(parity, getParam("parityid").c_str());
  Serial.printf("PARAM parityid = %s", parity);
  Serial.println("");
  strcpy(baud_rate, getParam("baud_rateid").c_str());

  Serial.printf("PARAM baud_rateid = %s", baud_rate);
  Serial.println("");
#endif
#ifdef lora_beelan
  strcpy(use_wifi, getParam("use_wifiid").c_str());
#endif
}

/**
 * callback notifying us of the need to save config
 */
void saveConfigCallback()
{
  Serial.println("Should save config");
  shouldSaveConfig = true;
}
/*======================================================================================*/
/**
 * This function makes the ESP32 as a Soft WiFi Access Point.
 * And you can connect to it using a WiFi station on the IP address printed on the serial
 * to configure it as a station that accesses another access point.
 */
void WiFiManagerSetup()
{

  if (!digitalRead(onDemandPin_no))
  {
#ifdef wim_bdq_w24_rb12_test
    digitalWrite(led_red, LOW);
#endif
#ifndef wall_sleep
    // pinMode(TRIGGER_PIN, INPUT_PULLUP);

    // wifiManager.setConfigPortalTimeout(180);

#ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
    const char *custom_baud_rate_str = "<br/><label for='baud_rateid'>Choose a baud_rate:</label>&nbsp&nbsp<select id='baud_rateid' name='baud_rateid'>baud rate"
                                       "<option value='9600'>--Select baud rate--</option><option value='1200'>1200</option><option value='4800'>4800</option><option value='9600'>9600</option>"
                                       "<option value='19200'>19200</option><option value='38400'>38400</option><option value='57600'>57600</option><option value='115200'>115200</option></select><br/>";
    new (&custom_baud_rate) WiFiManagerParameter(custom_baud_rate_str); // custom html input
    const char *custom_parity_str = "<label for='parityid'>Choose a parity:</label>&nbsp&nbsp&nbsp&nbsp&nbsp&nbsp&nbsp&nbsp&nbsp<select id='parityid' name='parityid'> parity "
                                    "<option value='0'>--Select parity--</option><option value='1'> SERIAL_8N1 </option><option value='2'> SERIAL_8N2 </option><option value='3'> SERIAL_8E1 </option>"
                                    "<option value='4'> SERIAL_8E2 </option><option value='5'> SERIAL_8O1 </option><option value='6'> SERIAL_8O2 </option></select><br/>";
    new (&custom_parity) WiFiManagerParameter(custom_parity_str); // custom html input
#endif
#ifdef lora_beelan
    const char *use_wifi_str = "<label for='use_wifiid'>Use wifi:</label>&nbsp&nbsp&nbsp&nbsp&nbsp&nbsp&nbsp&nbsp&nbsp<select id='use_wifiid' name='use_wifiid'> wifi "
                               "<option value='1'> use wifi</option><option value='0'> no wifi </option>"
                               "</select><br/>";
    new (&custom_use_wifi) WiFiManagerParameter(use_wifi_str); // custom html input
#endif
    /* set config save notify callback */
    wifiManager.setSaveConfigCallback(saveConfigCallback);
    wifiManager.setBreakAfterConfig(true);

/* add all your parameters here */
#ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
    // wifiManager.addParameter(&custom_mqtt_server);
    // wifiManager.addParameter(&custom_mqtt_port);
    // wifiManager.addParameter(&custom_user_name);
    // wifiManager.addParameter(&custom_user_password);

    wifiManager.addParameter(&custom_baud_rate);
    wifiManager.addParameter(&custom_parity);
    wifiManager.addParameter(&custom_slave_id);
#endif
#ifdef lora_beelan
    wifiManager.addParameter(&custom_use_wifi);
#endif
#ifdef lora_beelan
    wifiManager.addParameter(&custom_devEui);
    wifiManager.addParameter(&custom_appEui);
    wifiManager.addParameter(&custom_appKey);
#endif
    wifiManager.setSaveParamsCallback(saveParamCallback);

#endif
#ifndef wall_sleep
    Serial.println("access point mode");
#endif
    char ap_name[50];
    uint8_t MAC_array[6];
    WiFi.macAddress(MAC_array);
#ifndef ahu_board
    sprintf(ap_name, "Waeev_%02X%02X%02X%02X%02X%02X", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);
#else
    sprintf(ap_name, "iSSUAH_%02X%02X%02X%02X%02X%02X", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);
#endif

    if ((!wifiManager.startConfigPortal(ap_name, "p@ssw0rd")) ||
        (!wifiManager.autoConnect(ap_name, "p@ssw0rd")))
    {
      if (system_settings.use_wifi)
      {
        delay(3000);
        // reset and try again, or maybe put it to deep sleep

        ESP.restart();
        delay(5000);
      }
    }
  }
  else
  {
    // Serial.println("inside  else");
#ifdef wall_sleep
    if (send_data)
    {
#else
    if (system_settings.use_wifi)
    {
#endif
      /* reconnect to the WiFi if the connection is lost */
      if (WiFi.status() != WL_CONNECTED)
      {
        setup_wifi();
        return;
      }
    }
#ifndef wall_sleep
    return;
#endif
  }

#ifndef wall_sleep
  /* if you get here you have connected to the WiFi */
  Serial.println("connected...successfully :)");
#ifdef wim_bdq_w24_rb12_test
  digitalWrite(led_red, HIGH);
  delay(1000);
  digitalWrite(led_blue, LOW);
  delay(1000);
#endif

  // EEPROM.begin(512);
  // EEPROM.get(addr, system_settings);
#ifdef ahu_board
  strcpy(system_settings.mqtt_hostname, custom_mqtt_server.getValue());
  system_settings.mqtt_port = (uint16_t)atoi(custom_mqtt_port.getValue());
  strcpy(system_settings.username, custom_user_name.getValue());
  strcpy(system_settings.password, custom_user_password.getValue());
#endif

#ifdef lora_beelan
  system_settings.use_wifi = (uint8_t)atoi(use_wifi);
#endif
#ifdef lora_beelan
  strcpy((char *)system_settings.devEui, custom_devEui.getValue());
  strcpy((char *)system_settings.appEui, custom_appEui.getValue());
  strcpy((char *)system_settings.appKey, custom_appKey.getValue());
#endif

  // system_settings.write_to_eeprom = 5;

#ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
  // if(device_config.device_type == ahu_board){
  
  system_settings.baud_rate = (uint32_t)atoi(baud_rate);
  system_settings.parity = (uint8_t)atoi(parity);
  system_settings.slave_id = (uint32_t)atoi(custom_slave_id.getValue());
  Serial.println(system_settings.baud_rate);
  Serial.println(system_settings.parity);
  Serial.println(system_settings.slave_id);
//}
#endif

  /*EEPROM.put(addr, system_settings);
  EEPROM.commit();

  if (shouldSaveConfig)
  {
    writeFSParameters();
  }*/
  if (system_settings.use_wifi)
  {
    Serial.println("local ip");
    Serial.println(WiFi.localIP());
  }
#endif
}

/**
 * function to start the WiFi connection
 */
void setup_wifi()
{
  delay(10);
  uint8_t MAC_array[6] = {0};
  char hostname[30] = {0};

  //WiFi.macAddress(MAC_array);
  esp_wifi_get_mac(WIFI_IF_STA, MAC_array);
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X\n", MAC_array[0], MAC_array[1], MAC_array[2], MAC_array[3], MAC_array[4], MAC_array[5]);
  sprintf(hostname, "%s-%02x%02x", device_config.device_type, MAC_array[4], MAC_array[5]);
  Serial.println("Hostname: " + String(hostname));

  #ifndef wall_sleep
    Serial.println();
    Serial.print("Connecting ");
  #endif

#ifdef waeev_ifcmu_3f
  WiFi.setAutoReconnect(true);
  // WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE, INADDR_NONE);
  WiFi.setHostname(hostname);  
  WiFi.begin("hs-krn-gwl", "raspberry"); // fill in "Your WiFi SSID","Your Password"
  //WiFi.begin("wellnergy", "hadron^2019");
  delay(100);
#endif

#ifndef waeev_ifcmu_3f
  //WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE, INADDR_NONE);
  WiFi.setHostname(hostname);
  WiFi.begin();
  //  //WiFi.begin("saleh","SalehAmrMenna 321#Mo");
  //  //WiFi.begin("realme 3 Pro", "5cea72d3ffcd");
  // WiFi.begin("Wellnergy", "hadron^2017");
#endif

  while (WiFi.status() != WL_CONNECTED)
  {
#ifndef wall_sleep
    delay(500);
    Serial.print(".");
    if (wifi_connect_retry++ > 3)
    {
      wifi_connect_retry = 0;
      break;
    }
#else
    delay(1000);
    if (wifi_connect_retry++ > 10)
    {
      wifi_connect_retry = 0;
      break;
    }
#endif
    if (!digitalRead(onDemandPin_no))
    {
      delay(500);
      // reset and try again, or maybe put it to deep sleep
      ESP.restart();
      delay(5000);
    }
  }

#ifndef wall_sleep
  Serial.println("");
  if(WiFi.status() != WL_CONNECTED)
  {
    Serial.println("WiFi Not Getting Connected");
  }
  else
  {
    Serial.println("WiFi connected");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
  }
#endif
}
