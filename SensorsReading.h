#ifndef SENSORS_READING_H_
#define SENSORS_READING_H_

#define TEMPERATURE_REFERENCE 22
#define HUMIDITY_REFERENCE 40
#define EQCO2_REFERENCE 150
#define TVOC_REFERENCE 50

#define TEMPERATURE_WEIGHT 0.2
#define HUMIDITY_WEIGHT 3
#define EQCO2_WEIGHT 400
#define TVOC_WEIGHT 35
#define Fbattery 3700 // The default battery is 3700mv when the battery is fully charged

/**
   Structure for save sensors reading.
*/
struct reading
{

  /// sensors parameters
  int temprature;       // for BMP 180 sensor value in C degree.
  float light;          // for lux sensor for light Strength.
  int MQ135;            // for CO2 value in the air by MQ135 sensor
  float acc_x;          // ADXL345 Accelerometer X value
  float acc_y;          // ADXL345 Accelerometer Y value
  float acc_z;          // ADXL345 Accelerometer Z value
  bool IONA;            // ION Alarm status it boolen because the sensor return on or off value on the pin.
  bool PIR;             // PIR status it boolen because the sensor return on or off value on the pin.
  int sound;            // for analog value from the LM393 sound sensor
  float MICS_CO2;       // for CO2 value in the air by MICS sensor
  float MICS_VOC;       // for VOC value in the air by MICS sensor
  float BME_Temprature; // for BME sensor Temprature value in C degree.
  float BME_Pressure;   // for BME sensor Pressure value in hPa degree.
  float BME_Humidity;   // for BME sensor Humidity percentage.
  float BME_Gas;        // for BME sensor Gas value in KOhms degree.
  float BME_Altitude;   // for BME sensor Altitude value in m degree.
  float bosch_BME_Temprature;
  float bosch_BME_Pressure;
  float bosch_BME_Humidity;
  float bosch_BME_Gas;
  float bosch_BME_iaq;
  float bosch_BME_iaqAccuracy;
  float bosch_BME_staticIaq;
  float bosch_BME_co2Equivalent;
  float bosch_BME_breathVocEquivalent;
  float bosch_BME_WQI; // Wellbeing Quality Index
  int FSP_Pressure;    // for FSP sensor Pressure value in pa degree.
  unsigned int pm1;
  unsigned int pm25;
  unsigned int pm10;
  float ion_pos_avg;
  float ion_neg_avg;
  float ion_total_avg;
  float ion_pos_pc;
  float ion_neg_pc;
  float ion_neg_thr; // negative ions alarm threshold
  float ion_pos_thr; // positive ions alarm theshold
  float batt_level;  // battery level
  #ifdef ONE_WIRE_TEMP_SENSOR
  float oneWireTemperature;
  #endif
};

void sensors_init(void);
void read_co2_by_mq135(void);
void read_pri_sensor(void);
void read_ion_alr(void);
void read_lux(void);
void read_sound_sensor(void);
void read_MICS_sensor(void);
void read_BME680_sensor(void);
void read_bosch_BME680_sensor();

void read_FSP_sensor(void);
void displayTSLSensorDetails(void);
void configureSensor(void);
void advancedRead(void);
void simpleRead(void);
void read_bmp_temp_sensor(void);
#ifdef PM
unsigned int getCS(byte len);
#endif
bool GetSerialData(void);
void read_pm_sensor(void);
bool checkIaqSensorStatus(void);
void calculate_wqi(void);
void read_ionizer(void);
void read_ionizer_analog(void);
void read_battery_level(void);
void adcInIt(void);
double readBatPercentage(void);
#endif
#ifdef ONE_WIRE_TEMP_SENSOR
void readOneWireTempSensor(void);
#endif
