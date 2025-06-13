#include <Wire.h>
#include <Adafruit_BMP085.h> // library for use BMP 180 sensor with esp32
#include <BH1750.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <MQ135.h> // To mesure CO2 in the air
#include <MICS-VZ-89TE.h>
#include <SPI.h>
#include "main.h"
#include <esp_adc_cal.h>
#include <driver/adc.h>
#ifdef BME680
#include "Adafruit_BME680.h"
#endif
#include "tsl2561.h"
#include <SoftwareSerial.h>

#include "App_Adafruit_TSL2591.h"

#include "SensorsReading.h"
#include "ADXL345.h"
#include "MQTT.h"
#ifdef bosch_BME680
#include "bsec.h"
#include "Arduino.h"
#include "heltec.h"
#endif

#define BME_SCK 13
#define BME_MISO 12
#define BME_MOSI 11
#define BME_CS 10
#define SEALEVELPRESSURE_HPA (1013.25)

// Battery Parameters
#define MAXBATT 4200             // The default Lipo is 4200mv when the battery is fully charged.
#define MINBATT 3200             // The default Lipo is 3200mv when the battery is empty...this WILL be low on the 3.3v rail specs!!!

#define VOLTAGE_DIVIDER 3.20                     // Lora has 220k/100k voltage divider so need to reverse that reduction via (220k+100k)/100k on vbat GPIO37 or ADC1_1 (early revs were GPIO13 or ADC2_4 but do NOT use with WiFi.begin())
#define DEFAULT_VREF 1100                        // Default VREF use if no e-fuse calibration
#define VBATT_SMOOTH 50                          // Number of averages in sample
#define ADC_READ_STABILIZE 5                     // in ms (delay from GPIO control and ADC connections times)
#define HELTEC_V2_1 0                            // Set this to switch between GPIO13(V2.0) and GPIO37(V2.1) for VBatt ADC.
#define VBATT_GPIO 13                            // Heltec GPIO to toggle VBatt read connection ... WARNING!!! This also connects VEXT to VCC=3.3v so be careful what is on header.  Also, take care NOT to have ADC read connection in OPEN DRAIN when GPIO goes HIGH

extern Adafruit_ADXL345_Unified accel;

Adafruit_BMP085 bmp; // an Adafruit_BMP085 object to read temperature
bool BMP_flag;
int temperature;
extern float bme_temp_offset;
extern int8_t bme_humd_offset;
#ifdef envs_card
// AIR SENSOR
uint8_t AIR = MQ_135_AIRPin_no; // the pin no. that the MQ135 sensor Analog output connect to it
byte pri_sensor_pin = pri_sensor_pin_no;

MQ135 gasSensor = MQ135(AIR);
int ppm;
#ifdef BH_1750
BH1750 lightMeter(0x23);
#endif
#endif

#ifdef ionizer
extern int onDemandPin;
// Parameters for flying average
const int numReadings = 10;
int readings_neg[numReadings];
int readings_pos[numReadings];
int readIndex = 0;
long total_neg = 0;
long total_pos = 0;
long average_neg = 0;
long average_pos = 0;
#endif

#ifdef ionizer_analog
extern int onDemandPin;
// Parameters for flying average
const int numReadings = 5;
// byte ion_alr_sensor_pin = ion_alr;
float readings_neg[numReadings];
float readings_pos[numReadings];
float readings_pos_raw;
float readings_neg_raw;
float readings_pos_pc;
float readings_neg_pc;
float readings_total_pc;
int readIndex = 0;
float total_neg = 0;
float total_pos = 0;
float total_ions = 0;
float average_neg = 0;
float average_pos = 0;

#endif

#ifdef envs_card
// int sensors_time = 0;
int soundVal = 0;
extern int sound_a_Pin;
#endif
extern struct reading sensors_reading;
#ifdef FSP
extern int FSP_Pin;
#endif

byte data[32];            // create an array to store the response
unsigned long sampleTime; // variable to monitor time of each sample start
int sampleRate = 4000;    // sample rate in mS

#ifdef MICS
MICS_VZ_89TE appMICS_VZ_89TE = MICS_VZ_89TE();
#endif

#ifdef BME680
Adafruit_BME680 bme; // I2C
#endif

#ifdef bosch_BME680
                     // Create an object of the class Bsec
Bsec iaqSensor;
String output;
#ifdef wall_sleep
// if(device_config.device_type == wall_sleep){
RTC_DATA_ATTR uint8_t sensor_state[BSEC_MAX_STATE_BLOB_SIZE] = {0};
RTC_DATA_ATTR int64_t sensor_state_time = 0;
//}
#endif

#endif

#ifdef TSL2591
// connect SCL to I2C Clock
// connect SDA to I2C Data
// connect Vin to 3.3-5V DC
// connect GROUND to common ground
Adafruit_TSL2591 tsl = Adafruit_TSL2591(2591); // pass in a number for the sensor identifier (for your use later)
#endif

#ifdef bosch_BME680
/*
  Helper function to check status for bosch BME680 sensor
*/
bool checkIaqSensorStatus(void)
{
  if (iaqSensor.status != BSEC_OK)
  {
    if (iaqSensor.status < BSEC_OK)
    {
      output = "BSEC error code : " + String(iaqSensor.status);
      // DEBUG_PRINTLN(output);
      return false;
    }
    else
    {
      output = "BSEC warning code : " + String(iaqSensor.status);
      // DEBUG_PRINTLN(output);
    }
  }

  if (iaqSensor.bme680Status != BME680_OK)
  {
    if (iaqSensor.bme680Status < BME680_OK)
    {
      output = "Bosch BME680 error code : " + String(iaqSensor.bme680Status);
      // DEBUG_PRINTLN(output);
      return false;
    }
    else
    {
      output = "Bosch BME680 warning code : " + String(iaqSensor.bme680Status);
      // DEBUG_PRINTLN(output);
    }
  }
  return true;
}
#endif

//  char sensor_topic[MQTT_SENSOR_TOPIC_LENGTH];

/*
   start sensors
*/
void sensors_init(void)
{
#ifdef BMP_180
  if (!bmp.begin())
  {
    Serial.println("Could not find a valid BMP180 sensor, check wiring!");
    BMP_flag = false;
  }
  else
    BMP_flag = true;
#endif
  // Initialize the I2C bus (BH1750 library doesn't do this automatically)
  Wire.begin(SDApin, SCLpin); // On esp8266 you can select SCL and SDA pins using Wire.begin(D4, D3);

#ifdef BH_1750
  // begin returns a boolean that can be used to detect setup problems.
  if (lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE))
  {
    Serial.println(F("BH1750 Advanced begin"));
  }
  else
  {
    Serial.println(F("Error initialising BH1750"));
  }
#endif
  // Because appMICS_VZ_89TE.begin just call  Wire.begin(); so we stop it as long as we call  Wire.begin() for another sensors.
  //  appMICS_VZ_89TE.begin(); // sda=21 , scl=22
#ifdef ADXL
  adxl345_init();
#endif

#ifdef bosch_BME680
#ifdef ahu_board
  // if(device_config.device_type == ahu_board){
  // iaqSensor.begin(BME680_I2C_ADDR_SECONDARY, Wire);
  iaqSensor.begin(BME680_I2C_ADDR_PRIMARY, Wire);
  //}
#endif
#ifdef waeev_board
  // if(device_config.device_type == waeev_board)
  iaqSensor.begin(BME680_I2C_ADDR_PRIMARY, Wire);
  //}
#endif
#ifdef wall_board
  // if(device_config.device_type == wall_board)
  iaqSensor.begin(BME680_I2C_ADDR_PRIMARY, Wire);
  //}
#endif
#ifdef wall_sleep
  // if(device_config.device_type == "wall_sleep")
  iaqSensor.begin(BME680_I2C_ADDR_PRIMARY, Wire);
  //}
#endif
  output = "\nBSEC library version " + String(iaqSensor.version.major) + "." + String(iaqSensor.version.minor) + "." + String(iaqSensor.version.major_bugfix) + "." + String(iaqSensor.version.minor_bugfix);
  DEBUG_PRINTLN(output);
  bsec_virtual_sensor_t sensorList[10] = {
      BSEC_OUTPUT_RAW_TEMPERATURE,
      BSEC_OUTPUT_RAW_PRESSURE,
      BSEC_OUTPUT_RAW_HUMIDITY,
      BSEC_OUTPUT_RAW_GAS,
      BSEC_OUTPUT_IAQ,
      BSEC_OUTPUT_STATIC_IAQ,
      BSEC_OUTPUT_CO2_EQUIVALENT,
      BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
      BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
      BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
  };
#ifdef wall_sleep
  // if(device_config.device_type == "wall_sleep")
  float XS = 0.0025; // The returned reading is multiplied by this XS to get the battery voltage.
  uint16_t MUL = 1000;
  uint16_t MMUL = 100;

  if (sensor_state_time)
  {
    iaqSensor.setState(sensor_state);
    if (!checkIaqSensorStatus())
    {
      output = "\r\nFailed to set state!";
      return;
    }
    else
    {
      output = "\r\nSuccessfully set state from %lld", sensor_state_time;
    }
  }
  else
  {
    output = "\r\nSaved state missing";
  }
//}
#endif
  DEBUG_PRINTLN(output);
  iaqSensor.updateSubscription(sensorList, 10, BSEC_SAMPLE_RATE_ULP);
  checkIaqSensorStatus();

#endif

#ifdef BME680

  if (!bme.begin())
  {
    Serial.println("Could not find a valid BME680 sensor, check wiring!");
  }
  // Set up oversampling and filter initialization
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150); // 320*C for 150 ms
#endif

#ifdef TSL2591

  if (tsl.begin())
  {
    Serial.println(F("Found a TSL2591 sensor"));
    /* Display some basic information on this sensor */
    displayTSLSensorDetails();

    /* Configure the sensor */
    configureSensor();
  }
  else
  {
    Serial.println(F("No sensor found ... check your wiring?"));
    Serial.println(TSL2591_ADDR, HEX);
  }

#endif

#ifdef TSL2561
  tsl2561_init();
  //    advancedRead();
#endif

#ifdef PM
  pinMode(sleepPin, OUTPUT);
  digitalWrite(sleepPin, HIGH); // puts unit active (HIGH), sleep (LOW)
  //  Serial1.begin(sm_sensor_baud, SERIAL_8N1, SM_Rx_Pin, SM_Tx_Pin);

#ifdef waeev_board
  Serial2.begin(sm_sensor_baud); // baud rate, configuration
#endif
  sampleTime = millis();
#endif
}

void read_bmp_temp_sensor()
{
#ifdef BMP_180
  if (BMP_flag == true)
  {
    temperature = bmp.readTemperature();
    sensors_reading.temprature = temperature;
  }
#endif
}
/*
   Get the ppm of CO2 in the air
*/
#ifdef envs_card
void read_co2_by_mq135()
{

  ppm = gasSensor.getPPM();
  DEBUG_PRINT("CO2 Value: ");
  DEBUG_PRINTLN(ppm);
  sensors_reading.MQ135 = ppm;
}

/*
   read the pri_sensor_pin if = 1 so it detected someone if = 0 nobady detected.
*/
void read_pri_sensor()
{
  sensors_reading.PIR = digitalRead(pri_sensor_pin);
}

/*
   get the light level in lux and Lux = 1 Lm/m2 . Lm stand of
   Lumen : The unit for the quantity of light flowing from a source in any one second (the luminous power, or luminous flux) is called the lumen.
*/
void read_lux()
{
#ifdef BH_1750
  float lux = lightMeter.readLightLevel();
  //  DEBUG_PRINT("Light: ");
  //  DEBUG_PRINT(lux);
  //  DEBUG_PRINTLN(" lx");
  sensors_reading.light = lux;
#endif
  //  sprintf(sensor_topic, "Light");
  //  char s_value[10];
  //  sprintf(s_value, "%.2f",lux);
  ////  MQTT_Periodic_sensor(sensor_topic, s_value);
}

/*
   Read the analog output from sound sensor and display it on serial, then save the value to the readings strucure.
*/
void read_sound_sensor()
{
  delay(1);
  soundVal = analogRead(sound_a_Pin);
  delay(1);
  sensors_reading.sound = soundVal;
}

/*
   Read CO2 AND VOC values from MICS sensor and display it on serial, then save the value to the readings strucure.
*/

#endif

#ifdef ionizer_analog

#ifdef wim_ndq_lxx
void read_ion_alr()
{
  sensors_reading.IONA = digitalRead(ion_alr_sensor_pin);
}
#endif

#endif

#ifdef MICS
void read_MICS_sensor()
{
  appMICS_VZ_89TE.readSensor();
  float co = appMICS_VZ_89TE.getCO2();
  float voc = appMICS_VZ_89TE.getVOC();
  DEBUG_PRINT("co= ");
  DEBUG_PRINTLN(co);
  DEBUG_PRINT("vo= ");
  DEBUG_PRINTLN(voc);
  sensors_reading.MICS_CO2 = co;
  sensors_reading.MICS_VOC = voc;
  //  sprintf(sensor_topic, "CO2_2");
  //  char c_value[10];
  //  sprintf(c_value, "%.2f",co);
  //  MQTT_Periodic_sensor(sensor_topic, c_value);
  //  sprintf(sensor_topic, "VOC");
  //  char v_value[10];
  //  sprintf(v_value, "%.2f",voc);
  ////  MQTT_Periodic_sensor(sensor_topic, v_value);
}
#endif

void calculate_wqi(void)
{
  float deltaT = abs(sensors_reading.bosch_BME_Temprature - TEMPERATURE_REFERENCE);
  float deltaH = abs(sensors_reading.bosch_BME_Humidity - HUMIDITY_REFERENCE);
  float deltaCo2 = abs(sensors_reading.bosch_BME_co2Equivalent - EQCO2_REFERENCE);
  float deltaVoc = abs(sensors_reading.bosch_BME_breathVocEquivalent - TVOC_REFERENCE);

  float outputT = deltaT / TEMPERATURE_WEIGHT;
  float outputH = deltaH / HUMIDITY_WEIGHT;
  float outputCo2 = deltaCo2 / EQCO2_WEIGHT;
  float outputVoc = deltaVoc / TVOC_WEIGHT;

  float outputSum = outputT + outputH + outputCo2 + outputVoc;
  float percentage = (100 - outputSum);

  sensors_reading.bosch_BME_WQI = (percentage > 0) ? percentage : 0;
}

/*
  Read Temperature, Pressure, humidity, gas_resistance AND Altitude values from BME680 sensor and display it on serial, then save the value to the readings strucure.
*/
void read_bosch_BME680_sensor()
{
#ifdef bosch_BME680
  if (iaqSensor.run())
  { // If new data is available

    output += ", " + String(iaqSensor.rawTemperature);
    output += ", " + String(iaqSensor.pressure);
    output += ", " + String(iaqSensor.rawHumidity);
    output += ", " + String(iaqSensor.gasResistance);
    output += ", " + String(iaqSensor.iaq);
    output += ", " + String(iaqSensor.iaqAccuracy);
    output += ", " + String(iaqSensor.temperature);
    output += ", " + String(iaqSensor.humidity);
    output += ", " + String(iaqSensor.staticIaq);
    output += ", " + String(iaqSensor.co2Equivalent);
    output += ", " + String(iaqSensor.breathVocEquivalent);
    DEBUG_PRINTLN(output);
    sensors_reading.bosch_BME_Temprature = iaqSensor.temperature + bme_temp_offset;
    sensors_reading.bosch_BME_Pressure = iaqSensor.pressure;
    sensors_reading.bosch_BME_Humidity = iaqSensor.humidity + bme_humd_offset;
    sensors_reading.bosch_BME_Gas = iaqSensor.gasResistance;
    sensors_reading.bosch_BME_iaq = iaqSensor.iaq;
    sensors_reading.bosch_BME_iaqAccuracy = iaqSensor.iaqAccuracy;
    sensors_reading.bosch_BME_staticIaq = iaqSensor.staticIaq;
    sensors_reading.bosch_BME_co2Equivalent = iaqSensor.co2Equivalent;
    sensors_reading.bosch_BME_breathVocEquivalent = iaqSensor.breathVocEquivalent;

    // float deltaT = abs(sensors_reading.bosch_BME_Temprature - TEMPERATURE_REFERENCE);
    // float deltaH = abs(sensors_reading.bosch_BME_Humidity - HUMIDITY_REFERENCE);
    // float deltaCo2 = abs(sensors_reading.bosch_BME_co2Equivalent - EQCO2_REFERENCE);
    // float deltaVoc = abs(sensors_reading.bosch_BME_breathVocEquivalent - TVOC_REFERENCE);

    // float outputT = deltaT/TEMPERATURE_WEIGHT;
    // float outputH = deltaH/HUMIDITY_WEIGHT;
    // float outputCo2 = deltaCo2/EQCO2_WEIGHT;
    // float outputVoc = deltaVoc/TVOC_WEIGHT;

    // float outputSum = outputT + outputH + outputCo2 + outputVoc ;
    // float percentage = (100 - outputSum) ;

    // sensors_reading.bosch_BME_WQI = (percentage > 0) ? percentage : 0;

    calculate_wqi();
  }
  else
  {
    checkIaqSensorStatus();
  }
#endif
}

void bme_fn(void *pvParameters)
{
#ifdef bosch_BME680
  for (;;)
  {
    if (iaqSensor.run())
    { // If new data is available
      output = "";
      output += ", " + String(iaqSensor.rawTemperature);
      output += ", " + String(iaqSensor.pressure);
      output += ", " + String(iaqSensor.rawHumidity);
      output += ", " + String(iaqSensor.gasResistance);
      output += ", " + String(iaqSensor.iaq);
      output += ", " + String(iaqSensor.iaqAccuracy);
      output += ", " + String(iaqSensor.temperature);
      output += ", " + String(iaqSensor.humidity);
      output += ", " + String(iaqSensor.staticIaq);
      output += ", " + String(iaqSensor.co2Equivalent);
      output += ", " + String(iaqSensor.breathVocEquivalent);
      Serial.println(output);
      sensors_reading.bosch_BME_Temprature = iaqSensor.temperature;
      sensors_reading.bosch_BME_Pressure = iaqSensor.pressure;
      sensors_reading.bosch_BME_Humidity = iaqSensor.humidity;
      sensors_reading.bosch_BME_Gas = iaqSensor.gasResistance;
      sensors_reading.bosch_BME_iaq = iaqSensor.iaq;
      sensors_reading.bosch_BME_iaqAccuracy = iaqSensor.iaqAccuracy;
      sensors_reading.bosch_BME_staticIaq = iaqSensor.staticIaq;
      sensors_reading.bosch_BME_co2Equivalent = iaqSensor.co2Equivalent;
      sensors_reading.bosch_BME_breathVocEquivalent = iaqSensor.breathVocEquivalent;
    }
    else
    {
      checkIaqSensorStatus();
    }
    delay(100);
  }
#endif
}
/*
   Read Temperature, Pressure, humidity, gas_resistance AND Altitude values from BME680 sensor and display it on serial, then save the value to the readings strucure.
*/
void read_BME680_sensor()
{

#ifdef BME680
  if (!bme.performReading())
  {
    Serial.println("Failed to perform reading :(");
    return;
  }

  DEBUG_PRINT("Temperature = ");
  DEBUG_PRINT(bme.temperature);
  DEBUG_PRINTLN(" *C");

  DEBUG_PRINT("Pressure = ");
  DEBUG_PRINT(bme.pressure / 100.0);
  DEBUG_PRINTLN(" hPa");

  DEBUG_PRINT("Humidity = ");
  DEBUG_PRINT(bme.humidity);
  DEBUG_PRINTLN(" %");

  DEBUG_PRINT("Gas = ");
  DEBUG_PRINT(bme.gas_resistance / 1000.0);
  DEBUG_PRINTLN(" KOhms");

  DEBUG_PRINT("Approx. Altitude = ");
  DEBUG_PRINT(bme.readAltitude(SEALEVELPRESSURE_HPA));
  DEBUG_PRINTLN(" m");

  DEBUG_PRINTLN();

  sensors_reading.BME_Temprature = bme.temperature;
  sensors_reading.BME_Pressure = bme.pressure / 100.0;
  sensors_reading.BME_Humidity = bme.humidity;
  sensors_reading.BME_Gas = bme.gas_resistance / 1000.0;
  sensors_reading.BME_Altitude = bme.readAltitude(SEALEVELPRESSURE_HPA);

  ///////////////////////////////////
  //  sprintf(sensor_topic, "Temperature");
  //  char t_value[10];
  //  sprintf(t_value, "%.2f",bme.temperature);
  //  MQTT_Periodic_sensor(sensor_topic, t_value);
  //  sprintf(sensor_topic, "Pressure1");
  //  char p_value[10];
  //  sprintf(p_value, "%.2f",bme.pressure);
  //  MQTT_Periodic_sensor(sensor_topic, p_value);
  //  sprintf(sensor_topic, "Humidity");
  //  char h_value[10];
  //  sprintf(h_value, "%.2f",bme.humidity);
  //  MQTT_Periodic_sensor(sensor_topic, h_value);
  //  sprintf(sensor_topic, "Gas_resistance");
  //  char g_value[10];
  //  sprintf(g_value, "%.2f",bme.gas_resistance);
  //  MQTT_Periodic_sensor(sensor_topic, g_value);
  //  sprintf(sensor_topic, "Altitude");
  //  char a_value[10];
  //  sprintf(a_value, "%.2f",sensors_reading.BME_Altitude);
  ////  MQTT_Periodic_sensor(sensor_topic, a_value);
#endif
}

/*
   Read Pressure analog value from FSP sensor, display it on the serial and save it in the readings strucure.
*/
void read_FSP_sensor()
{
  int fsp_value = 0;
#ifdef FSP
  DEBUG_PRINT("FSP = ");
  fsp_value = analogRead(FSP_Pin);
  DEBUG_PRINT(fsp_value);
  DEBUG_PRINTLN(" pa");
  sensors_reading.FSP_Pressure = fsp_value;
  //  sprintf(sensor_topic, "Pressure2");
  //  char s_value[10];
  //  sprintf(s_value, "%d",fsp_value);
  ////  MQTT_Periodic_sensor(sensor_topic, s_value);
#endif
}

/*
    Displays some basic information on this sensor from the unified
    sensor API sensor_t type (see Adafruit_Sensor for more information)
*/
/**************************************************************************/
void displayTSLSensorDetails(void)
{
#ifdef TSL2591
  sensor_t sensor;
  tsl.getSensor(&sensor);
  DEBUG_PRINTLN(F("------------------------------------"));
  DEBUG_PRINT(F("Sensor:       "));
  DEBUG_PRINTLN(sensor.name);
  DEBUG_PRINT(F("Driver Ver:   "));
  DEBUG_PRINTLN(sensor.version);
  DEBUG_PRINT(F("Unique ID:    "));
  DEBUG_PRINTLN(sensor.sensor_id);
  DEBUG_PRINT(F("Max Value:    "));
  DEBUG_PRINT(sensor.max_value);
  DEBUG_PRINTLN(F(" lux"));
  DEBUG_PRINT(F("Min Value:    "));
  DEBUG_PRINT(sensor.min_value);
  DEBUG_PRINTLN(F(" lux"));
  DEBUG_PRINT(F("Resolution:   "));
  DEBUG_PRINT(sensor.resolution);
  DEBUG_PRINTLN(F(" lux"));
  DEBUG_PRINTLN(F("------------------------------------"));
  DEBUG_PRINTLN(F(""));
#endif
}

/**************************************************************************/
/*
    Configures the gain and integration time for the TSL2591
*/
/**************************************************************************/
void configureSensor(void)
{
#ifdef TSL2591
  // You can change the gain on the fly, to adapt to brighter/dimmer light situations
  // tsl.setGain(TSL2591_GAIN_LOW);    // 1x gain (bright light)
  tsl.setGain(TSL2591_GAIN_MED); // 25x gain
  // tsl.setGain(TSL2591_GAIN_HIGH);   // 428x gain

  // Changing the integration time gives you a longer time over which to sense light
  // longer timelines are slower, but are good in very low light situtations!
  // tsl.setTiming(TSL2591_INTEGRATIONTIME_100MS);  // shortest integration time (bright light)
  // tsl.setTiming(TSL2591_INTEGRATIONTIME_200MS);
  tsl.setTiming(TSL2591_INTEGRATIONTIME_300MS);
  // tsl.setTiming(TSL2591_INTEGRATIONTIME_400MS);
  // tsl.setTiming(TSL2591_INTEGRATIONTIME_500MS);
  // tsl.setTiming(TSL2591_INTEGRATIONTIME_600MS);  // longest integration time (dim light)

  /* Display the gain and integration time for reference sake */
  DEBUG_PRINTLN(F("------------------------------------"));
  DEBUG_PRINT(F("Gain:         "));
  tsl2591Gain_t gain = tsl.getGain();
  switch (gain)
  {
  case TSL2591_GAIN_LOW:
    DEBUG_PRINTLN(F("1x (Low)"));
    break;
  case TSL2591_GAIN_MED:
    DEBUG_PRINTLN(F("25x (Medium)"));
    break;
  case TSL2591_GAIN_HIGH:
    DEBUG_PRINTLN(F("428x (High)"));
    break;
  case TSL2591_GAIN_MAX:
    DEBUG_PRINTLN(F("9876x (Max)"));
    break;
  }
  DEBUG_PRINT(F("Timing:       "));
  DEBUG_PRINTDEC((tsl.getTiming() + 1) * 100);
  DEBUG_PRINTLN(F(" ms"));
  DEBUG_PRINTLN(F("------------------------------------"));
  DEBUG_PRINTLN(F(""));
#endif
}

/*
    Show how to read IR and Full Spectrum at once and convert to lux
*/
/**************************************************************************/
void advancedRead(void)
{
  // More advanced data read example. Read 32 bits with top 16 bits IR, bottom 16 bits full spectrum
  // That way you can do whatever math and comparisons you want!
#ifdef TSL2591
  uint32_t lum = tsl.getFullLuminosity();
  uint16_t ir, full;
  ir = lum >> 16;
  full = lum & 0xFFFF;
  DEBUG_PRINT(F("[ "));
  DEBUG_PRINT(millis());
  DEBUG_PRINT(F(" ms ] "));
  DEBUG_PRINT(F("IR: "));
  DEBUG_PRINT(ir);
  DEBUG_PRINT(F("  "));
  DEBUG_PRINT(F("Full: "));
  DEBUG_PRINT(full);
  DEBUG_PRINT(F("  "));
  DEBUG_PRINT(F("Visible: "));
  DEBUG_PRINT(full - ir);
  DEBUG_PRINT(F("  "));
  DEBUG_PRINT(F("Lux: "));
  DEBUG_PRINTLN(tsl.calculateLux(full, ir));
  sensors_reading.light = tsl.calculateLux(full, ir);
  //  sprintf(sensor_topic, "Light");
  //  char s_value[10];
  //  sprintf(s_value, "%.2f",sensors_reading.light);
  ////  MQTT_Periodic_sensor(sensor_topic, s_value);
#endif
}

/*
    Shows how to perform a basic read on visible, full spectrum or
    infrared light (returns raw 16-bit ADC values)
*/
void simpleRead(void)
{
#ifdef TSL2591
  // Simple data read example. Just read the infrared, fullspecrtrum diode
  // or 'visible' (difference between the two) channels.
  // This can take 100-600 milliseconds! Uncomment whichever of the following you want to read
  uint16_t x = tsl.getLuminosity(TSL2591_VISIBLE);
  // uint16_t x = tsl.getLuminosity(TSL2591_FULLSPECTRUM);
  // uint16_t x = tsl.getLuminosity(TSL2591_INFRARED);
  sensors_reading.light = x;
  DEBUG_PRINT(F("[ "));
  DEBUG_PRINT(millis());
  DEBUG_PRINT(F(" ms ] "));
  DEBUG_PRINT(F("Luminosity: "));
  DEBUG_PRINTLNDEC(x);
#endif
}
/*
    Read the mp sensor data and save it to sensors_reading structure
*/
/**************************************************************************/
void read_pm_sensor(void)
{

#ifdef PM
  if (millis() >= (sampleRate + sampleTime))
  {
    // digitalWrite(sleepPin, HIGH); //puts unit active (HIGH), sleep (LOW)
    sampleTime = millis(); // resets timer before printing output
    // sendRequest(readPM, 5, 32); //comms request to sensor, command string, string length ex CRC, response length in bytes inc CRC
    if (GetSerialData())
    { // request to get data, if CRC OK, then print and display
      DEBUG_PRINT((data[4] & 0x3F) << 8 | data[5]);
      DEBUG_PRINT(", "); // PM1 Standard Smoke
      DEBUG_PRINT((data[6] & 0x3F) << 8 | data[7]);
      DEBUG_PRINT(", "); // PM2.5 Standard Smoke
      DEBUG_PRINT((data[8] & 0x3F) << 8 | data[9]);
      DEBUG_PRINT(", "); // PM10 Standard Smoke

      //////
      Serial.print((data[4] & 0x3F) << 8 | data[5]);
      Serial.print(", "); // PM1 Standard Smoke
      Serial.print((data[6] & 0x3F) << 8 | data[7]);
      Serial.print(", "); // PM2.5 Standard Smoke
      Serial.print((data[8] & 0x3F) << 8 | data[9]);
      Serial.print(", "); // PM10 Standard Smoke

      ///
      sensors_reading.pm1 = (data[4] & 0x3F) << 8 | data[5];
      sensors_reading.pm25 = (data[6] & 0x3F) << 8 | data[7];
      sensors_reading.pm10 = (data[8] & 0x3F) << 8 | data[9];
    }
    else
    {
      Serial.print(F("No data"));
    }
    Serial.println();
    // digitalWrite(sleepPin, LOW); //puts unit active (HIGH), sleep (LOW)
  }
#endif
}

#ifdef PM
//___________________________sub routine to read value from module_________________

bool GetSerialData()
{ // get lots - post sort method
  byte message[64];
  int CRC = 0;
  //  mySerial.readBytes(message, 64);   //read 64 streamed bytes
#ifdef waeev_board
  Serial2.readBytes(message, 64); // read 64 streamed bytes
#endif
#ifdef modbus_rtu // changed from ahu_board to modbus_rtu for ion meter specs
  Serial.readBytes(message, 64);
#endif

  for (byte i = 0; i < 32; i++)
  { // look for ox42, 0x4D sequence and load data from stream
    if (message[i] == 0x42 && message[i + 1] == 0x4D)
    {
      for (byte j = 0; j < 32; j++)
      {
        data[j] = message[i];
        i++;
      }
      break;
    }
  }

  if ((data[30] * 256 + data[31]) == getCS(30))
  { // Cyclical Redundancy Check
    return true;
  }
  else
  {
    return false;
  }
}

unsigned int getCS(byte len) // Compute the checksum
{
  unsigned int var = 0;
  for (int i = 0; i < len; i++)
  {
    var += data[i];
  }
  return var;
}
#endif

// read ion meter data. this is called every second by the main loop.

#ifdef ionizer

void read_ionizer()
{

  // subtract the last reading:
  total_neg = total_neg - readings_neg[readIndex];
  total_pos = total_pos - readings_pos[readIndex];
  // read the sensor:
  readings_neg[readIndex] = ((analogRead(ion_neg) * (199900 / 4095)));
  readings_pos[readIndex] = ((analogRead(ion_pos) * (199900 / 4095)));
  // add value to total:
  total_neg = total_neg + readings_neg[readIndex];
  total_pos = total_pos + readings_pos[readIndex];
  // handle index
  DEBUG_PRINT(F("Totale negativi:   "));
  DEBUG_PRINT(analogRead(ion_neg));
  DEBUG_PRINT(F("Totale Positivi:   "));
  DEBUG_PRINT(analogRead(ion_pos));
  readIndex = readIndex + 1;

  if (readIndex >= numReadings)
  {
    readIndex = 0;
  }
  // calculate the average:
  sensors_reading.ion_neg_avg = total_neg / numReadings;
  sensors_reading.ion_pos_avg = total_pos / numReadings;
  // DEBUG_PRINT  (F("Ioni Positivi:   ")); DEBUG_PRINT(analogRead(ion_pos));
  // DEBUG_PRINT  (F("Ioni negativi:   ")); DEBUG_PRINT(analogRead(ion_neg));
  DEBUG_PRINT(F("Negative ionizer last minute Average:"));
  DEBUG_PRINT(sensors_reading.ion_neg_avg);
  DEBUG_PRINT(F("Positive ionizer last minute Average:"));
  DEBUG_PRINT(sensors_reading.ion_pos_avg);
}
#endif

#ifdef ionizer_analog

#ifdef wim_ndq_lxx

void read_ionizer_analog()
{
  // DEBUG_PRINTLN("---------- Line 740 Sensors Reading - Read Ionizer analog --------------------------- ");
  /* Serial.println(digitalRead(onDemandPin));*/

  // subtract the last reading:
  // total_neg = total_neg - readings_neg[readIndex];
  // read the sensor:

  for (readIndex = 0; readIndex < 10; readIndex++)
  {
    readings_neg_raw = (analogRead(ion_neg));
    readings_neg_pc = (readings_neg_raw / 4095) * 100;
    readings_neg[readIndex] = readings_neg_pc;
    DEBUG_PRINT(F("Read negative raw:   "));
    DEBUG_PRINTLN(analogRead(ion_neg));
    // DEBUG_PRINT  (F("negativi/4095:   ")); DEBUG_PRINT(readings_neg_raw);
    DEBUG_PRINT(F("actual negative %:   "));
    DEBUG_PRINTLN(readings_neg_pc);
    //  add value to total:
    total_neg = total_neg + readings_neg[readIndex];
    // handle index
    DEBUG_PRINT(F("Totale negativi:   "));
    DEBUG_PRINTLN(total_neg);
    delay(1000);
  }
  // calculate the average:
  sensors_reading.ion_neg_avg = total_neg / readIndex;
  // DEBUG_PRINT  (F("Ioni Positivi:   ")); DEBUG_PRINT(analogRead(ion_pos));
  // DEBUG_PRINT  (F("Ioni negativi:   ")); DEBUG_PRINT(analogRead(ion_neg));
  DEBUG_PRINT(F("Negative ionizer last minute Average:"));
  DEBUG_PRINTLN(sensors_reading.ion_neg_avg);
  total_neg = 0;
  // DEBUG_PRINTLN("---------- Line 810 Sensors Reading - Read Analog Ionizer --------------------------- ");
  // Serial.println(digitalRead(onDemandPin));*/
}
#endif

#ifdef wim_bmq_lxx
void read_ionizer_analog()
{
  // DEBUG_PRINTLN("---------- Line 740 Sensors Reading - Read Ionizer analog --------------------------- ");
  // Serial.println(digitalRead(onDemandPin));

  // subtract the last reading:
  total_neg = total_neg - readings_neg[readIndex];
  total_pos = total_pos - readings_pos[readIndex];
  // read the sensor:
  readings_pos_raw = (analogRead(ion_pos));
  readings_neg_raw = (analogRead(ion_neg));
  readings_pos_pc = (readings_pos_raw / 4095) * 100;
  readings_neg_pc = (readings_neg_raw / 4095) * 100;
  readings_neg[readIndex] = readings_neg_pc;
  readings_pos[readIndex] = readings_pos_pc;
  DEBUG_PRINT(F("Read negativi:   "));
  DEBUG_PRINT(analogRead(ion_neg));
  DEBUG_PRINT(F("Read Positivi:   "));
  DEBUG_PRINT(analogRead(ion_pos));
  // DEBUG_PRINT  (F("negativi/4095:   ")); DEBUG_PRINT(readings_neg_raw);
  // DEBUG_PRINT  (F("Positivi/4095:   ")); DEBUG_PRINT(readings_pos_raw);
  // DEBUG_PRINT  (F("negativi %:   ")); DEBUG_PRINT(readings_neg_pc);
  // DEBUG_PRINT  (F("Positivi %:   ")); DEBUG_PRINT(readings_pos_pc);
  //  add value to total:
  total_neg = total_neg + readings_neg[readIndex];
  total_pos = total_pos + readings_pos[readIndex];
  // handle index
  // DEBUG_PRINT  (F("Totale negativi:   ")); DEBUG_PRINT(total_neg);
  // DEBUG_PRINT  (F("Totale Positivi:   ")); DEBUG_PRINT(total_pos);
  readIndex = readIndex + 1;

  if (readIndex >= numReadings)
  {
    readIndex = 0;
  }
  // calculate the average:
  sensors_reading.ion_neg_avg = total_neg / numReadings;
  sensors_reading.ion_pos_avg = total_pos / numReadings;
  // DEBUG_PRINT  (F("Ioni Positivi:   ")); DEBUG_PRINT(analogRead(ion_pos));
  // DEBUG_PRINT  (F("Ioni negativi:   ")); DEBUG_PRINT(analogRead(ion_neg));
  DEBUG_PRINT(F("Negative ionizer last minute Average:"));
  DEBUG_PRINT(sensors_reading.ion_neg_avg);
  DEBUG_PRINT(F("Positive ionizer last minute Average:"));
  DEBUG_PRINT(sensors_reading.ion_pos_avg);
  // DEBUG_PRINTLN("---------- Line 810 Sensors Reading - Read Analog Ionizer --------------------------- ");
  // Serial.println(digitalRead(onDemandPin));
}
#endif

#ifdef wim_bdq_w24_rb12_test

void read_ionizer_analog()
{
  // DEBUG_PRINTLN("---------- Line 740 Sensors Reading - Read Ionizer analog --------------------------- ");
  // Serial.println(digitalRead(onDemandPin));

  // subtract the last reading:
  // total_neg = total_neg - readings_neg[readIndex];
  // read the sensor:

  for (readIndex = 0; readIndex < 15; readIndex++)
  {
    readings_neg_raw = (analogRead(ion_neg));
    readings_pos_raw = (analogRead(ion_pos));
    readings_neg_pc = (readings_neg_raw / 4095.00) * 100.00;
    readings_pos_pc = (readings_pos_raw / 4095.00) * 100.00;

    // check if the sum of positive and negative is above 100%
    if ((readings_pos_raw + readings_neg_raw) < 4095.00)
    {
      readings_total_pc = ((readings_pos_raw + readings_neg_raw) / 4095.00) * 100.00;
    }
    else
    {
      readings_total_pc = 100.00;
    }

    readings_neg[readIndex] = readings_neg_pc;
    readings_pos[readIndex] = readings_pos_pc;
    /*^^DEBUG_PRINT(F("Read negative raw:   "));
    DEBUG_PRINTLN(readings_neg_raw);
    DEBUG_PRINT(F("Read positive raw:   "));
    DEBUG_PRINTLN(readings_pos_raw);
    DEBUG_PRINT(F("Read Total Ions raw:   "));
    DEBUG_PRINTLN(readings_neg_raw + readings_pos_raw);
    // DEBUG_PRINT  (F("negativi/4095:   ")); DEBUG_PRINT(readings_neg_raw);
    DEBUG_PRINT(F("actual negative %:   "));
    DEBUG_PRINTLN(readings_neg_pc);
    DEBUG_PRINT(F("actual positive %:   "));
    DEBUG_PRINTLN(readings_pos_pc);
    DEBUG_PRINT(F("actual total %:   "));
    DEBUG_PRINTLN(readings_total_pc);*/
    //  add value to total:
    total_neg = total_neg + readings_neg[readIndex];
    total_pos = total_pos + readings_pos[readIndex];
    // check if the sum of positive and negative is above 100%
    if ((total_neg + total_pos) < 100.00)
    {
      total_ions = total_neg + total_pos;
    }
    else
    {
      total_ions = 100.00;
    }
    // handle index
    /*^^DEBUG_PRINT(F("Total negative:   "));
    DEBUG_PRINTLN(total_neg);
    DEBUG_PRINT(F("Total positive:   "));
    DEBUG_PRINTLN(total_pos);
    DEBUG_PRINT(F("Total ions:   "));
    DEBUG_PRINTLN(total_ions);*/
    delay(1000);
  }
  // calculate the average:
  sensors_reading.ion_neg_avg = total_neg / readIndex;
  sensors_reading.ion_pos_avg = total_pos / readIndex;
  if ((sensors_reading.ion_neg_avg + sensors_reading.ion_pos_avg) < 100)
  {
    sensors_reading.ion_total_avg = sensors_reading.ion_neg_avg + sensors_reading.ion_pos_avg;
  }
  else
  {
    sensors_reading.ion_total_avg = 100;
  }

  // DEBUG_PRINT  (F("Ioni Positivi:   ")); DEBUG_PRINT(analogRead(ion_pos));
  // DEBUG_PRINT  (F("Ioni negativi:   ")); DEBUG_PRINT(analogRead(ion_neg));
  /*^^^^^DEBUG_PRINT(F("Negative ionizer last minute Average:"));
  DEBUG_PRINTLN(sensors_reading.ion_neg_avg);
  DEBUG_PRINT(F("Positive ionizer last minute Average:"));
  DEBUG_PRINTLN(sensors_reading.ion_pos_avg);
  DEBUG_PRINT(F("Total ionizer last minute Average:"));
  DEBUG_PRINTLN(sensors_reading.ion_total_avg);*/
  total_neg = 0;
  total_pos = 0;
  total_ions = 0;
  // DEBUG_PRINTLN("---------- Line 810 Sensors Reading - Read Analog Ionizer --------------------------- ");
  // Serial.println(digitalRead(onDemandPin));
}
#endif

#ifdef wall_sleep

void read_battery_level(byte batt_level_pin)
{

  double reading = analogRead(pin); // Reference voltage is 3v3 so maximum reading is 3v3 = 4095 in range 0 to 4095
  if (reading < 1 || reading >= 4095)
    // return 0;
    // return -0.000000000009824 * pow(reading,3) + 0.000000016557283 * pow(reading,2) + 0.000854596860691 * reading + 0.065440348345433;
    return -0.000000000000016 * pow(reading, 4) + 0.000000000118171 * pow(reading, 3) - 0.000000301211691 * pow(reading, 2) + 0.001109019271794 * reading + 0.034143524634089;
} // Added an improved polynomial, use either, comment out as required

// See more APIs about ADC here: https://github.com/Heltec-Aaron-Lee/WiFi_Kit_series/blob/master/esp32/cores/esp32/esp32-hal-adc.h

/* ADC readings v voltage
 *  y = -0.000000000009824x3 + 0.000000016557283x2 + 0.000854596860691x + 0.065440348345433
 // Polynomial curve match, based on raw data thus:
 *   464     0.5
 *  1088     1.0
 *  1707     1.5
 *  2331     2.0
 *  2951     2.5
 *  3775     3.0
 *
 */

#endif

/*
#ifdef wim_bdq_lxx
void read_ionizer_analog()
{
  // DEBUG_PRINTLN("---------- Line 740 Sensors Reading - Read Ionizer analog --------------------------- ");
  // Serial.println(digitalRead(onDemandPin));

  // subtract the last reading:
  total_neg = total_neg - readings_neg[readIndex];
  total_pos = total_pos - readings_pos[readIndex];
  total_ions = total_neg + total_pos;
  // read the sensor:
  readings_pos_raw = (analogRead(ion_pos));
  readings_neg_raw = (analogRead(ion_neg));
  readings_pos_pc = (readings_pos_raw / 4095) * 100;
  readings_neg_pc = (readings_neg_raw / 4095) * 100;
  readings_neg[readIndex] = readings_neg_pc;
  readings_pos[readIndex] = readings_pos_pc;
  DEBUG_PRINT(F("Read negativi:   "));
  DEBUG_PRINTLN(analogRead(ion_neg));
  DEBUG_PRINTLN(F("Read Positivi:   "));
  DEBUG_PRINT(analogRead(ion_pos));
  DEBUG_PRINTLN(F("Read totali:   "));
  DEBUG_PRINT(readings_neg[readIndex] + readings_pos[readIndex]);
  // DEBUG_PRINT  (F("negativi/4095:   ")); DEBUG_PRINT(readings_neg_raw);
  // DEBUG_PRINT  (F("Positivi/4095:   ")); DEBUG_PRINT(readings_pos_raw);
  // DEBUG_PRINT  (F("negativi %:   ")); DEBUG_PRINT(readings_neg_pc);
  // DEBUG_PRINT  (F("Positivi %:   ")); DEBUG_PRINT(readings_pos_pc);
  //  add value to total:
  total_neg = total_neg + readings_neg[readIndex];
  total_pos = total_pos + readings_pos[readIndex];
  total_ions = total_neg + total_pos;
  // handle index
  // DEBUG_PRINT  (F("Totale negativi:   ")); DEBUG_PRINT(total_neg);
  // DEBUG_PRINT  (F("Totale Positivi:   ")); DEBUG_PRINT(total_pos);
  readIndex = readIndex + 1;

  if (readIndex >= numReadings)
  {
    readIndex = 0;
  }
  // calculate the average:
  sensors_reading.ion_neg_avg = total_neg / numReadings;
  sensors_reading.ion_pos_avg = total_pos / numReadings;
  sensors_reading.ion_total_avg = sensors_reading.ion_neg_avg + sensors_reading.ion_pos_avg;
  // DEBUG_PRINT  (F("Ioni Positivi:   ")); DEBUG_PRINT(analogRead(ion_pos));
  // DEBUG_PRINT  (F("Ioni negativi:   ")); DEBUG_PRINT(analogRead(ion_neg));
  DEBUG_PRINT(F("Negative ionizer last minute Average:"));
  DEBUG_PRINTLN(sensors_reading.ion_neg_avg);
  DEBUG_PRINT(F("Positive ionizer last minute Average:"));
  DEBUG_PRINTLN(sensors_reading.ion_pos_avg);
  DEBUG_PRINT(F("Total ions last minute Average:"));
  DEBUG_PRINTLN(sensors_reading.ion_total_avg);
  // DEBUG_PRINTLN("---------- Line 810 Sensors Reading - Read Analog Ionizer --------------------------- ");
  // Serial.println(digitalRead(onDemandPin));
}

#endif
*/

#endif

esp_adc_cal_characteristics_t *adc_chars;

// Poll the proper ADC for VBatt on Heltec Lora 32 with GPIO21 toggled
uint16_t ReadVBatt()
{
  uint32_t reading = 666;

  digitalWrite(VBATT_GPIO, LOW); // ESP32 Lora v2.1 reads on GPIO37 when GPIO21 is low
  delay(ADC_READ_STABILIZE);     // let GPIO stabilize

#if (defined(HELTEC_V2_1))
  pinMode(ADC1_CHANNEL_4, OPEN_DRAIN); // ADC GPIO37
  reading = adc1_get_raw(ADC1_CHANNEL_4);
  pinMode(ADC1_CHANNEL_4, INPUT); // Disconnect ADC before GPIO goes back high so we protect ADC from direct connect to VBATT (i.e. no divider)
#else
  pinMode(ADC2_CHANNEL_4, OPEN_DRAIN); // ADC GPIO13
  adc2_get_raw(ADC2_CHANNEL_4, ADC_WIDTH_BIT_12, &reading);
  pinMode(ADC2_CHANNEL_4, INPUT); // Disconnect ADC before GPIO goes back high so we protect ADC from direct connect to VBATT (i.e. no divider
#endif

  uint16_t voltage = esp_adc_cal_raw_to_voltage(reading, adc_chars);
  voltage *= VOLTAGE_DIVIDER;

  return voltage;
} 

//  Use a buffer to average/sample ADC
uint16_t Sample()
{
  static uint8_t i = 0;
  static uint16_t samp[VBATT_SMOOTH];
  static int32_t t = 0;
  static bool f = true;
  if (f)
  {
    for (uint8_t c = 0; c < VBATT_SMOOTH; c++)
    {
        samp[c] = 0;
    }
    f = false;
  }             // Initialize the sample array first time
  t -= samp[i]; // doing a rolling recording, so remove the old rolled around value out of total and get ready to put new one in.
  if (t < 0)
  {
    t = 0;
  }

  // ADC read
  uint16_t voltage = ReadVBatt();
  samp[i] = voltage;
  #if defined(__DEBUG) && __DEBUG > 0
    Serial.printf("ADC Raw Reading[%d]: %d", i, voltage);
  #endif
  t += samp[i];

  if (++i >= VBATT_SMOOTH)
  {
    i = 0;
  }
  uint16_t s = round(((float)t / (float)VBATT_SMOOTH));
  #if defined(__DEBUG) && __DEBUG > 0
  Serial.printf("   Smoothed of %d/%d = %d\n", t, VBATT_SMOOTH, s);
  #endif  

  return s;
}

double drawBattery(uint16_t voltage)
{
  uint16_t v = voltage;
  if (v < MINBATT)
  {
    v = MINBATT;
  }
  if (v > MAXBATT)
  {
    v = MAXBATT;
  }
  double pct = map(v, MINBATT, MAXBATT, 0, 100);
  //uint8_t bars = round(pct / 10.0);
    
  #if defined(__DEBUG) && __DEBUG > 0
    static uint8_t c = 0;
    if ((c++ % 10) == 0)
    {
      c = 1;
      Serial.printf("VBAT: %dmV [%4.1f%%] %d bars\n", voltage, pct, bars);
    }
  #endif

  return pct;
}

void adcInIt(void)
{
  // Characterize ADC at particular atten
  #if (defined(HELTEC_V2_1))
      adc_chars = (esp_adc_cal_characteristics_t *)calloc(1, sizeof(esp_adc_cal_characteristics_t));
      esp_adc_cal_value_t val_type = esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_6, ADC_WIDTH_BIT_12, DEFAULT_VREF, adc_chars);
      adc1_config_width(ADC_WIDTH_BIT_12);
      adc1_config_channel_atten(ADC1_CHANNEL_4, ADC_ATTEN_DB_6);
  #else
      // Use this for older V2.0 with VBatt reading wired to GPIO13
      adc_chars = (esp_adc_cal_characteristics_t *)calloc(1, sizeof(esp_adc_cal_characteristics_t));
      esp_adc_cal_value_t val_type = esp_adc_cal_characterize(ADC_UNIT_2, ADC_ATTEN_DB_6, ADC_WIDTH_BIT_12, DEFAULT_VREF, adc_chars);
      adc2_config_channel_atten(ADC2_CHANNEL_4, ADC_ATTEN_DB_6);
  #endif

  Serial.print("ADC Calibration: ");
  if (val_type == ESP_ADC_CAL_VAL_EFUSE_VREF)
  {
    Serial.println("eFuse Vref");
  }
  else if (val_type == ESP_ADC_CAL_VAL_EFUSE_TP)
  {
    Serial.println("Two Point");
  }
  else
  {
    Serial.printf("Default[%dmV]\n", DEFAULT_VREF);
  }

  // Prime the Sample register
  for (uint8_t i = 0; i < VBATT_SMOOTH; i++)
  {
    Sample();
  }

  pinMode(VBATT_GPIO, OUTPUT);
  digitalWrite(VBATT_GPIO, LOW); // ESP32 Lora v2.1 reads on GPIO37 when GPIO21 is low
  delay(ADC_READ_STABILIZE);     // let GPIO stabilize
}

double readBatPercentage(void)
{
  uint16_t voltage = Sample();
  double perc = drawBattery(voltage);
  delay(ADC_READ_STABILIZE);

  return perc;
}
