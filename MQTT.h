#ifndef MQTT_H_
#define MQTT_H_

#include <Arduino.h>
#include "main.h"


/* For mqtt connection status the default is DISCONNECTED and CONNECTED when connect */
enum mqtt_connection_status {
  DISCONNECTED,
  CONNECTED,
};

/**
   Structure for saved settings in the config json file
*/
struct settings {

  /// mqtt parameters
  char mqtt_hostname[MQTT_HOSTNAME_LENGTH];
  uint16_t mqtt_port;
  char username[MQTT_USERNAME_LENGTH]; /// MQTT username.
  char password[MQTT_PASSWORD_LENGTH]; /// MQTT password.
  uint16_t ota_update; // Flag for know if OTA happen
  uint16_t write_to_eeprom;  // Flag for know if wifi manager write to the eeprom
//  char sub_topic[MQTT_SUB_TOPIC_LENGTH];
//  char status_topic[MQTT_STATUS_TOPIC_LENGTH]; //status
//  char on_message[ON_MESSAGE_LENGTH];
//  char off_message[OFF_MESSAGE_LENGTH];
//  char pwm_topic[MQTT_PWM_MAX_LENGTH];
  uint8_t use_wifi;

#ifdef modbus_rtu //changed from ahu_board to modbus_rtu for ion meter specs
//if(device_config.device_type == ahu_board){
  // AHU modbus RTU 
  long baud_rate;
  uint8_t parity;
  uint8_t slave_id;
//}
#endif

#ifdef lora_beelan
char devEui[30];  //= "0000000000000001";
char appEui[30];  // = "0000000000000001";
char appKey[40];  // = "00000000000000000000000000000001";
#endif
uint8_t write_flag;
};

//void MQTT_Periodic_status(void);
void MQTT_init();
void MQTT_Log(const char* t, const char* b, bool retain);
void callback(char* topic, byte* payload, unsigned int length);
void control_status(int val);
void control_startup(int val);
void MQTT_loop();
void reconnect();
void construct_status_topic(void) ;

void set_relay_on();
void set_relay_off();
void MQTT_Periodic_sensor(const char* sensor, const char* sensor_value);
void MQTT_Periodic_status();

#endif
