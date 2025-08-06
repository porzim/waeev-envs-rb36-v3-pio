#ifndef MAIN_H_
#define MAIN_H_
#include <stdint.h>

struct devices
{

  // device configurations
  char device_type[100];
  char controllable;
  // available sensors
  char bme;
  char mics;
  char fsp;
  char presence;
  char pm;
  uint16_t ota_update;
};

/* For relay status ON if open, OFF if close and IDLE_S */
enum RelayState
{
  IDLE_S,
  ON,
  OFF
};

#define waeev_board
// #define wll_s_wf_320
// #define wtt_s_wf_160
// #define wtt_s_wf_160
// #define wim_bd_lxx
// #define wim_nd_lxx
// #define wim_ndq_lxx
// #define wim_bdq_lxx
// #define wim_bdq_w24_rb12_test
#define waeev_ifcmu_3f_cs_v3
// #define waeev_ifcmu_3f
// #define wim_ion_bds_l8
// #define wim_ion_bmr_l8
// #define ahu_board
// #define arduino_ota
// #define wall_board
//  define wall_sleep

#define C_LORA
// #define C_ESP32

// #define envs_board /// advanced sensors card

#define MQTT_BROKER "172.22.4.5"
#define MQTT_PORT 1883
#define MQTT_USERNAME ""
#define MQTT_PASS ""

#define LORA_DEVEUI "0000000000000010"
#define LORA_APPEUI "0000000000000010"
#define LORA_APPKEY "00000000000000000000000000000001"

#define MAX_SUBSCRIBE_MESSAGE_LENGTH 100
#define STATUS_TOPIC_LENGTH 50
#define STATUS_MESSAGE_PUBLIS_INTERVAL 10000
#define STATUS_JSON_SIZE 500 /// staus message buffer. sent periodically to MQTT
#define FW_VERSION_MAX_STRING_LENGTH 9
// #define FIRMWARE_VERSION "1.10.44"
#ifdef wall_board
#define FIRMWARE_VERSION "1.10.53"
#elif defined(wll_s_wf_320)
#define FIRMWARE_VERSION "1.11.1"
#elif defined(wtt_s_wf_160)
#define FIRMWARE_VERSION "1.11.1"
#elif defined(wim_ion_bmr_l8)
#define FIRMWARE_VERSION "1.11.2"
#elif defined(wim_ion_bds_l8)
#define FIRMWARE_VERSION "1.11.2"
#elif defined(wim_bd_lxx)
#define FIRMWARE_VERSION "1.1.01"
#elif defined(wim_nd_lxx)
#define FIRMWARE_VERSION "1.0.00"
#elif defined(wim_bdq_lxx)
#define FIRMWARE_VERSION "1.0.01"
#elif defined(wim_bdq_w24_rb12_test)
#define FIRMWARE_VERSION "1.0.00"
#elif defined(waeev_envs)
#define FIRMWARE_VERSION "1.0.00"
#elif defined(waeev_ifcmu_3f_cs_v3)
#define FIRMWARE_VERSION "1.0.08"
#define HARDWARE_VERSION "v3"
#elif defined(waeev_ifcmu_3f)
#define FIRMWARE_VERSION "1.1.00"
#define HARDWARE_VERSION "v2"
#elif defined(wim_ndq_lxx)
#define FIRMWARE_VERSION "1.0.00"
#elif defined(wall_sleep)
#define FIRMWARE_VERSION "1.10.51"
#elif defined(ahu_board) && defined(C_LORA)
#define FIRMWARE_VERSION "1.10.52"
#elif defined(ahu_board) && defined(C_ESP32)
#define FIRMWARE_VERSION "1.10.57"
#endif

#define MQTT_HOSTNAME_LENGTH 50
#define MQTT_USERNAME_LENGTH 50
#define MQTT_PASSWORD_LENGTH 50
#define MQTT_SUB_TOPIC_LENGTH 50
#define MQTT_STATUS_TOPIC_LENGTH 50
#define ON_MESSAGE_LENGTH 11
#define OFF_MESSAGE_LENGTH 11
#define MQTT_PWM_MAX_LENGTH 50
//#define MQTT_SOCKET_TIMEOUT 2
#define MQTT_SENSOR_TOPIC_LENGTH 50
#define WAKE_UP_TIME 60000
// define the data upload interval
#define WAEEVCONTROL_UPDATE_INTERVAL 30000 // 300000
#define MODBUS_UPDATE_INTERVAL 4000

#ifdef wim_ion_bmr_l8 // waeev standard
#define bosch_BME680
#define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
#define NEOPIXEL
#define fan_drive
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define ionizer
// #define ionizer_analog
#define ion_pos 32
#define ion_neg 33
#define modbus_rtu
#endif

#ifdef wim_ion_bds_l8 // Analog ionizer
#define bosch_BME680
#define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
#define NEOPIXEL
#define fan_drive
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define ionizer_analog
#define ion_pos 32
#define ion_neg 33
// #define modbus_rtu
#endif

#ifdef wim_bdq_lxx // Bipolar Ion monitor
#define bosch_BME680
// #define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
#define NEOPIXEL
// #define fan_drive
#define vext5_pin 4
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define onDemandPin_no 39
// #define sleep_pm_relay 23
// #define led_red 13
// #define led_blue 15
// #define led_yellow 2
#define PixelPin_no 12
#define ionizer_analog
#define ion_pos 37
#define ion_neg 38
// #define batt_level_pin 25
// #define modbus_rtu
#endif

#ifdef wim_bdq_w24_rb12_test // Bipolar Ion monitor
#define bosch_BME680
// #define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
#define NEOPIXEL
// #define fan_drive
#define vext5_pin 4
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define onDemandPin_no 39
// #define sleep_pm_relay 23
// #define led_red 23
// #define led_blue 13
// #define led_green 15
#define PixelPin_no 12
// #define ionizer_analog
// #define ion_pos 37
// #define ion_neg 38
// #define battery_pin 32
#define modbus_rtu
#endif

#ifdef waeev_envs // Waeev Environmental monitoring
#define bosch_BME680
// #define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
// #define NEOPIXEL
// #define fan_drive
// #define vext5_pin 4
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define onDemandPin_no 39
// #define sleep_pm_relay 23
// #define led_red 23
// #define led_blue 13
// #define led_green 15
// #define PixelPin_no 12
// #define ionizer_analog
// #define ion_pos 37
// #define ion_neg 38
// #define battery_pin 32
#define modbus_rtu
#endif

#ifdef waeev_ifcmu_3f_cs_v3 // Waeev fancoil management
#define bosch_BME680
#define SDApin 34
#define SCLpin 35
#define MODBUS_RTU_TX 17 //  for waeev wall 17
#define MODBUS_RTU_RX 18 // for waeev wall 16
#define MAX485_RE_NEG 19
#define MAX485_DE 19
// #define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
// #define NEOPIXEL
// #define fan_drive
// #define vext5_pin 4
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define onDemandPin_no 39
// #define sleep_pm_relay 23
// #define led_red 23
// #define led_blue 13
// #define led_green 15
// #define PixelPin_no 12
// #define ionizer_analog
// #define ion_pos 37
// #define ion_neg 38
// #define battery_pin 32
#define modbus_rtu
#endif

#ifdef waeev_ifcmu_3f // Waeev fancoil management
#define bosch_BME680
#define SDApin 2
#define SCLpin 22
#define MODBUS_RTU_TX 10 //  for waeev wall 17
#define MODBUS_RTU_RX 9  // for waeev wall 16
#define MAX485_RE_NEG 23
#define MAX485_DE 23
#define ONE_WIRE_DATA 12
// #define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
// #define NEOPIXEL
// #define fan_drive
// #define vext5_pin 4
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define onDemandPin_no 39
// #define sleep_pm_relay 23
// #define led_red 23
// #define led_blue 13
// #define led_green 15
// #define PixelPin_no 12
// #define ionizer_analog
// #define ion_pos 37
// #define ion_neg 38
// #define battery_pin 32
#define modbus_rtu
#define ONE_WIRE_TEMP_SENSOR
#define THERMOSTAT_THRESHOLD_TRIG_WAIT_TIME   30000    // 5 min
#endif

#ifdef wim_nd_lxx // Negative Ion detector
#define bosch_BME680
// #define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
#define NEOPIXEL
// #define fan_drive
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define ionizer_analog
#define ion_pos 32
#define ion_neg 33
#define ion_alr 39
#define modbus_rtu
#endif

#ifdef wim_ndq_lxx // Negative Ion detector and iaq
#define bosch_BME680
// #define ADXL
// #define TSL2591 /not to be used
// #define TSL2561
// #define AUDIO
#define NEOPIXEL
// #define fan_drive
// #define pir_sensor
// #define mq135      // air (gas)sensor
// #define PM
#ifdef C_LORA
#define lora_beelan
#endif
#define onDemandPin_no 25
#define ionizer_analog
#define ion_pos 32
#define ion_neg 38
#define ion_alr 26 // changed from 39 from new card
// #define modbus_rtu
// #define sound_d_Pin_no  32
// #define FSP_Pin_no 36
#define PixelPin_no 12
#define sleep_relay 23
#define led_red 6
#define led_blue 8
#define led_yellow 7
#define led_clk 11
#define hw_led_enabled
#endif

#ifdef ahu_board
#define bosch_BME680
#define MICS
#define FSP
#define PM
#define fan_drive
#define modbus_rtu
// #define lora
#ifdef C_LORA
#define lora_beelan
#endif
#endif

#ifdef wall_board
#define bosch_BME680
#define MICS
#define GPIO_Pin_no 2
#endif

#ifdef wall_sleep
#define bosch_BME680
#define GPIO_Pin_no 2
#endif

// #define modbus_rtu
// #if defined(modbus_rtu) && defined(C_LORA)
// #define             MODBUS_RTU_TX                 23   //  for waeev wall 17
// #define             MODBUS_RTU_RX                  17    // for waeev wall 16
#if defined(modbus_rtu) && defined(waeev_ifcmu_3f)
#define MODBUS_RTU_TX 10 //  for waeev wall 17
#define MODBUS_RTU_RX 9  // for waeev wall 16
#define MAX485_RE_NEG 23
#define MAX485_DE 23
#define SDApin 2
#define SCLpin 22
#elif defined(modbus_rtu) && defined(C_ESP32)
#define MODBUS_RTU_TX 17 //  for waeev wall 17
#define MODBUS_RTU_RX 16 // for waeev wall 16
#endif

#if defined(ahu_board)
#define GPIO_Pin_no 13 // relay pin
#endif

#if defined(waeev_board)
#define GPIO_Pin_no 2 // relay pin
#endif

/*
#ifdef C_LORA
#ifdef waeev_board
//#define relay_pin 2
#endif
*/

#ifdef ahu_board
// if(device_config.device_type == ahu_board){
#define onDemandPin_no 25
#define relay_pin 13
#endif

#ifdef envs_board
#define sound_a_Pin_no 38   // ADC1 pin
#define MQ_135_AIRPin_no 37 // the pin no. that the MQ135 sensor Analog output connect to it
#define pri_sensor_pin_no 39
#endif

#ifdef C_ESP32
#define onDemandPin_no 5
#define sound_a_Pin_no 33 // ADC1 pin

#ifdef waeev_board
#define pri_sensor_pin_no 39
#define MQ_135_AIRPin_no 32
#else
#define pri_sensor_pin_no 35
#define MQ_135_AIRPin_no 34 // the pin no. that the MQ135 sensor Analog output connect to it
#endif
#endif

// #define PM

#ifdef PM
#define sm_sensor_baud 9600
#ifdef waeev_board
#define sleepPin 15
#elif defined(ahu_board)
#define sleepPin 2
#endif
#define SM_Rx_Pin 9  // for esp32 9    ///////16 //D5, Connector Pin 4, 04L Pin 9 Tx
#define SM_Tx_Pin 10 // for esp322 10   ////////17 //D6, Connector Pin 5, 04L Pin 7 Rx
#endif

#define DEBUG

#ifdef DEBUG
#define DEBUG_PRINT(x) Serial.print(x)
#define DEBUG_PRINTDEC(x) Serial.print(x, DEC)
#define DEBUG_PRINTLN(x) Serial.println(x)
#define DEBUG_PRINTLNDEC(x) Serial.println(x, DEC)
#define DEBUG_PRINTF(x) Serial.printf(x)
#define DEBUG_PRINTF3(x, y, z) Serial.printf(x)
#else
#define DEBUG_PRINT(x)
#define DEBUG_PRINTDEC(x)
#define DEBUG_PRINTLN(x)
#define DEBUG_PRINTLNDEC(x)
#define DEBUG_PRINTF(x)
#define DEBUG_PRINTF3(x, y, z)
#endif

#ifdef fan_drive
void set_relay_on();
void set_relay_off();
void control(int l_fan_speed);
#endif

#ifdef modbus_rtu
// if(device_config.device_type == ahu_board){
void init_modbusrtu(void);
//}
#endif

#endif
