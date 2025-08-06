#include "firmware_update.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

#define DEBUG_ESP_HTTP_UPDATE
#define DEBUG_ESP_PORT Serial
#include <HTTPUpdate.h>
#include "main.h"
#include "app_watchdog.h"
#include <EEPROM.h>
#include "MQTT.h"

char latest_fw_ver[FW_VERSION_MAX_STRING_LENGTH] = "";
const char fw_ver[FW_VERSION_MAX_STRING_LENGTH] = FIRMWARE_VERSION;
bool update_fw = false;
uint32_t update_time = 0, update_fw_req_check_time = 0;

#define NO_UPDATE_REQUEST_STRING "No update request received"
const char no_update_request_str[] = NO_UPDATE_REQUEST_STRING;
const char *update_status_str_ptr = no_update_request_str;

#define UPDATE_ERROR_STRING "Error updating firmware"
const char update_error_str[] = UPDATE_ERROR_STRING;

// #define SERVER_NAME "http://www.the-diy-life.co"
#define SERVER_NAME "https://otas.waeevcontrol.com"

// #define SERVER_NAME "http://www.d-hybrid.com/fu"

extern struct settings system_settings;
extern uint addr;
extern struct devices device_config;
extern uint addr_dt_e;
extern char otaUrl[50];
extern uint8_t deepSleepEnb;

/*char *getOtaServerName(void)
{
  strcpy(otaUrl, SERVER_NAME);
  return otaUrl;
}*/

bool check_fw_update_available()
/* function checks if a new version is available on server */
{
  // First check for 2 no of dots in the version string
  char tmpStr[10] = {0};
  uint8_t dotCnt = 0;
  strncpy(tmpStr, latest_fw_ver, sizeof(tmpStr));
  for (uint8_t i = 0; i < sizeof(tmpStr); i++)
  {
    if (tmpStr[i] == '.')
    {
      dotCnt++;
    }
  }
  if (dotCnt != 2)
  {
    Serial.println("Not valid version string");
    return false;
  }

  // Compare version number
  String newFwVer = String(latest_fw_ver);
  String currFwVer = String(fw_ver);
  if (newFwVer > currFwVer)
  {
    Serial.println("New Version Found:" + newFwVer);
    return true;
  }
  else
  {
    Serial.println("Device have latest version");
  }
  return false;
}

void get_latest_fw_version_periodic_handler(void)
/* function that checks if the time is elasped to check and if correct version is available for the specific unit type*/
{  
  // every CHECK_FOR_UPDATE_TIME_SPAN = 15 min update the update time to current time
  if (!deepSleepEnb)
  {
    if (millis() - update_time > (uint32_t)CHECK_FOR_UPDATE_TIME_SPAN)
    {
      update_time = millis();
      if(initClientForFwUpdate())
      {
        firmware_update();
      }
    }
  }
  else
  {
    if(initClientForFwUpdate())
    {
      firmware_update();
    }
  }
}

bool initClientForFwUpdate(void)
{
#ifndef wall_sleep // to debug
  // Serial.println("Update version check...");
  // Serial.println("My IP address: ");
  // Serial.println(WiFi.localIP());
#endif
  HTTPClient httpClient;
  httpClient.setTimeout(1000);
  char url[100];
  memset(url, '\0', sizeof(url));
  strcpy(url, otaUrl);
  // Serial.print("My OTA Url:");
  // Serial.println(otaUrl);
  // Serial.println(url);
#ifdef wall_board
  // if(device_config.device_type == wall_board)
  strcat(url, "/fv_wall_sensor");
  httpClient.begin(url);

#elif defined(wim_ion_bmr_l8)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_wim_ion_bmr_l8");
  httpClient.begin(url);

#elif defined(wim_ion_bds_l8)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_wim_ion_bds_l8");
  httpClient.begin(url);

#elif defined(waeev_board) && defined(C_ESP32)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_waeev_sensor_esp32");
  httpClient.begin(url);

#elif defined(wim_nd_lxx)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_wim_nd_lxx");
  httpClient.begin(url);

#elif defined(wim_ndq_lxx)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_wim_ndq_lxx");
  httpClient.begin(url);

#elif defined(wim_bdq_lxx)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_wim_bdq_lxx");
  httpClient.begin(url);

#elif defined(wim_bdq_w24_rb12_test)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_wim_bdq_w24_rb12_test");
  httpClient.begin(url);

#elif defined(waeev_envs)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_waeev_envs");
  httpClient.begin(url);

#elif defined(waeev_ifcmu_3f)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_waeev_ifcmu_3fu_v2");
  httpClient.begin(url);

#elif defined(waeev_ifcmu_3f_cs)
  // else if(device_config.device_type == waeev_board)
  strcat(url, "/fv_waeev_ifcmu_3f_cs");
  httpClient.begin(url);

#elif defined(wall_sleep)
  // else if(device_config.device_type == wall_sleep)
  strcat(url, "/fv_wall_sleep");
  httpClient.begin(url);

#else
#ifdef C_LORA
  strcat(url, "/fv_ahu_sensor");
  httpClient.begin(url);
#elif defined(C_ESP32)
  strcat(url, "/fv_ahu_sensor_esp32");
  httpClient.begin(url);
#endif
#endif

  int httpCode = httpClient.GET();
#ifndef wall_sleep
  Serial.println(httpCode);
#endif
  if (httpCode == 200)
  {
#ifndef wall_sleep
    // Serial.println("version check...");
#endif
    String newFWVersion = httpClient.getString();
    Serial.println(newFWVersion);
#ifndef wall_sleep
    // Serial.println(newFWVersion);
#endif
    memset(latest_fw_ver, 0, FW_VERSION_MAX_STRING_LENGTH);
    newFWVersion.toCharArray(latest_fw_ver, sizeof(latest_fw_ver));

    if (check_fw_update_available())
    {
      update_fw = true;
      return true;
    }
  }
  return false;
}

void firmware_update(void)
/* function that perform the fw update downloading the correct files*/
{
  static uint32_t lastTicks = 0;

  // WiFiClient client;
  WiFiClientSecure client;
  client.setInsecure();
  // Reading data over SSL may be slow, use an adequate timeout
  client.setTimeout(12000 / 1000); // timeout argument is defined in seconds for setTimeout
  if (!deepSleepEnb)
  {
    watchdog_long_process_notify(1);
  }
  DEBUG_PRINTLN("Updating SPIFFS...");
  //      watchdog_long_process_notify(true);
  char url[120];
  memset(url, '\0', sizeof(url));
  strcpy(url, otaUrl);

  httpUpdate.onStart([]() {
        DEBUG_PRINTLN("OTA started");
    });

  httpUpdate.onProgress([](int cur, int total) {
        if(millis() - lastTicks >= 2000)
        {
          lastTicks = millis();
          Serial.printf("OTA Progress: %d%%\n", (cur * 100) / total);
        }
        yield(); // Allow other tasks to run
        if(!deepSleepEnb)   watchdog_long_process_notify(1);
    });

  httpUpdate.onEnd([]() {
        DEBUG_PRINTLN("OTA finished");
    });
// t_httpUpdate_return ret =
#ifdef wall_board
  // if(device_config.device_type == wall_board)
  strcat(url, "/wall_sensorFS.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(wim_ion_bmr_l8)
  strcat(url, "/wim_ion_bmr_l8.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(wim_ion_bds_l8)
  strcat(url, "/wim_ion_bds_l8.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(wim_nd_lxx)
  strcat(url, "/wim_nd_lxx.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(wim_ndq_lxx)
  strcat(url, "/wim_ndq_lxx.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(wim_bdq_lxx)
  strcat(url, "/wim_bdq_lxx.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(wim_bdq_w24_rb12_test)
  strcat(url, "/wim_bdq_w24_rb12_test.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(waeev_ifcmu_3f_cs)
  strcat(url, "/waeev_ifcmu_3f_cs.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(waeev_ifcmu_3f)
  strcat(url, "/waeev_ifcmu_3fu_v2_spiffs.bin");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(waeev_board) && defined(C_ESP32)
  strcat(url, "/waeev_boardFS_esp32.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);

#elif defined(wall_sleep)
  strcat(url, "/wall_sensorFS.img");
  // else if(device_config.device_type == wall_sleep)
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);
#else
#ifdef C_LORA
  strcat(url, "/ahu_sensorFS.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);
#elif defined(C_ESP32)
  strcat(url, "/ahu_sensorFS_esp32.img");
  t_httpUpdate_return ret = httpUpdate.updateSpiffs(client, url);
#endif
#endif
  if (!deepSleepEnb)
  {
    watchdog_long_process_notify(1);
  }

  if (ret != HTTP_UPDATE_OK)
  {
    DEBUG_PRINTLN("HTTP_UPDATE_FAILED Error");
    DEBUG_PRINTLNDEC(httpUpdate.getLastError());
    DEBUG_PRINTLN(httpUpdate.getLastErrorString().c_str());
    DEBUG_PRINTLNDEC(ret);
  }
  else
  {
    DEBUG_PRINTLN("SPIFFS OTA Done");
    //return;
  }
  if (1 /*ret == HTTP_UPDATE_OK*/)
  {
    Serial.println("Update sketch...");

    EEPROM.begin(512);
    EEPROM.get(addr, system_settings);
    EEPROM.get(addr_dt_e, device_config);

    // Set the ota_update flag to true and save it in eeprom.
    system_settings.ota_update = 5;
    device_config.ota_update = 5;

    EEPROM.put(addr, system_settings);
    EEPROM.put(addr_dt_e, device_config);
    EEPROM.commit();
    //Serial.print("system_settings.ota_update: ");
    //Serial.println(system_settings.ota_update);
    //Serial.print("device_config.ota_update: ");
    //Serial.println(device_config.ota_update);

    memset(url, '\0', sizeof(url));
    strcpy(url, otaUrl);

    if (!deepSleepEnb)
    {
      watchdog_long_process_notify(1);
    }

#ifdef wall_board
    strcat(url, "/wall_sensor.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(wim_ion_bmr_l8)
    strcat(url, "/wim_ion_bmr_l8.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(wim_ion_bds_l8)
    strcat(url, "/wim_ion_bds_l8.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(wim_nd_lxx)
    strcat(url, "/wim_nd_lxx.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(wim_ndq_lxx)
    strcat(url, "/wim_ndq_lxx.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(wim_bdq_lxx)
    strcat(url, "/wim_bdq_lxx.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(wim_bdq_w24_rb12_test)
    strcat(url, "//wim_bdq_w24_rb12_test.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(waeev_envs)
    strcat(url, "/waeev_envs.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(waeev_ifcmu_3f_cs)
    strcat(url, "/waeev_ifcmu_3f_cs.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(waeev_ifcmu_3f)
    strcat(url, "/waeev_ifcmu_3fu_v2_fw.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(waeev_board) && defined(C_ESP32)
    strcat(url, "/waeev_board_esp32.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);

#elif defined(wall_sleep)
    strcat(url, "/wall_sleep.bin");
    // else if(device_config.device_type == wall_sleep)
    t_httpUpdate_return ret = httpUpdate.update(client, url);
#else
#ifdef C_LORA
    strcat(url, "/ahu_sensor.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);
#elif defined(C_ESP32)
    strcat(url, "/ahu_sensor_esp32.bin");
    t_httpUpdate_return ret = httpUpdate.update(client, url);
#endif
#endif
    if (!deepSleepEnb)
    {
      watchdog_long_process_notify(1);
    }

    switch (ret)
    {
    case HTTP_UPDATE_FAILED:
      DEBUG_PRINT("HTTP_UPDATE_FAILED Error ");
      DEBUG_PRINTDEC(httpUpdate.getLastError());
      DEBUG_PRINTLN(httpUpdate.getLastErrorString().c_str());

      break;
    case HTTP_UPDATE_NO_UPDATES:
      DEBUG_PRINTLN("HTTP_UPDATE_NO_UPDATES");

      break;

    case HTTP_UPDATE_OK:
      DEBUG_PRINTLN("Sketch OTA Done");
      break;
    }
  }
  else
  {
    DEBUG_PRINTLN("Error updating flash");
    DEBUG_PRINTDEC(httpUpdate.getLastError());
    DEBUG_PRINTLN(httpUpdate.getLastErrorString().c_str());
    update_status_str_ptr = update_error_str;
  }
  //     watchdog_long_process_notify(false);

  if (!deepSleepEnb)
  {
    watchdog_long_process_notify(0);
  }
}
/*
void fw_update_req_check_periodic_handler(void)
{
  if (deepSleepEnb == 0)
  {
    // every CHECK_FOR_UPDATE_REQUEST_TIME_SPAN = 2 min update the update time to current time
    if (millis() - update_fw_req_check_time > CHECK_FOR_UPDATE_REQUEST_TIME_SPAN)
    {
      update_fw_req_check_time = millis();
    }
  }
  if (update_fw == true)
  {
    update_fw = false;    
    firmware_update();    
  }
}
*/
void fw_update_periodic_handler()
{
  /* this function is the one called at each single main loop execution if wif is available*/

  get_latest_fw_version_periodic_handler();

  //fw_update_req_check_periodic_handler();
}
