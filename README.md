# ESP32 Air Sanitizer
----
## Description

> This project is for measurement air quality by using Sensors like MQ135, sound sensor, analog air sensor,... 
and control RGB leds and relay dependent on the reading of this sensors. By using ESP32.

## Hardware
1. esp32
2. Neopixel LED
3. BMP 180 temprature sensor
4. Relay
5. MQ135 Gas sensor
6. BH1750 sensor
7. ADXL345 Accelerometer
8. PIR sensor
9. LM393 sound sensor
10. MICS-VZ-89TE sensor
11. BME680 sensor


## External Libraries

### ArduinoJson
We are using andruino json library by Benoît Blanchon to create and read the configration file in the SPIFFS, Benoît Blanchon thank you. To install ArduinoJson [library](https://github.com/bblanchon/ArduinoJson).

### Wifi Manager development branch
We are using wifi manager library by tzapu to manage the changes in the WiFi settings (SSID and Password), So thanks to tzapu. 
To install wifi manager [library](https://github.com/tzapu/WiFiManager/tree/development).

### PubSubClient
This library provides a client for doing simple publish/subscribe messaging with
a server that supports MQTT. To install PubSubClient [library](https://github.com/knolleary/pubsubclient).

### ESPAsyncWebServer
Async HTTP and WebSocket Server for ESP8266 Arduino
To install ESPAsyncWebServer [library](https://github.com/me-no-dev/ESPAsyncWebServer#espasyncwebserver).

### Wire and Adafruit_BMP085
This is a library for the Adafruit BMP085/BMP180 Barometric Pressure + Temp sensor
Designed specifically to work with the Adafruit BMP085 or BMP180 Breakout, and it dependent on Wire library.
To install BMP085 [library](https://github.com/adafruit/Adafruit-BMP085-Library).

### MQ135
First version of an Arduino Library for the MQ135 gas sensor it read only the CO2 value in the air.
To install MQ135 [library](https://github.com/GeorgK/MQ135).

### BH1750
An Arduino library for the digital light sensor breakout boards containing the BH1750FVI IC.
To install MQ135 [library](https://github.com/claws/BH1750).

### Adafruit_ADXL345_U
Unified driver for the ADXL345 Accelerometer. It is based on Adafruit's Unified Sensor Library (https://github.com/adafruit/Adafruit_Sensor).
The Adafruit Unified Sensor Library provides a common interface and data type for any supported sensor. It defines some basic information about the sensor (sensor limits, etc.), and returns standard SI units of a specific type and scale for each supported sensor type.
You can use the data right away because it's already converted to SI units that you understand and can compare, rather than meaningless values like 0..1023.
To install Adafruit_ADXL345_U [library](https://github.com/adafruit/Adafruit_ADXL345).

### modbus-esp8266
A library that allows your ESP8266/ESP32 to communicate via Modbus protocol, acting as a master, slave or both. Supports IP via wireless network (Modbus IP) and RTU via Serial line (Modbus RTU).
To install modbus-esp8266 [library](https://github.com/emelianov/modbus-esp8266)

### MICS-VZ-89TE
Provides a tested Arduino and ESP8266 library to read data from the MICS-VZ-89TE - Indoor Air Quality Sensor from SGX Sensortech Limited.
To install MICS-VZ-89TE [library](https://github.com/HGrabas/MICS-VZ-89TE)

### Adafruit_BME680
This is a library for the BME680 sensor, this se can measurement temperature, humidity, barometric pressure, and VOC gas sensing capabilities.
The library designed specifically to work with the Adafruit BME680 Breakout, but it can work with any BME680 sensor.
To install BME680 [library](https://github.com/adafruit/Adafruit_BME680).

### BSEC-Arduino-library
The BSEC  library has been conceptualized to provide a higher-level signal processing and fusion for the BME680. The library receives compensated sensor values from the sensor API. It processes the BME680 signals to provide the requested sensor outputs . to download this library and integrate its binary source file [library](https://docs.google.com/document/d/1zUiJka0JvpIaSufYzAj1RgMU353Cic8u_nU65hyqpEs/edit).

### Adafruit_TSL2591
This is an Arduino library for the TSL2591 digital luminosity (light) sensors.
To install Adafruit_TSL2591 [library](https://github.com/adafruit/Adafruit_TSL2591_Library)

### NeoPixelBus
Arduino NeoPixel library

A library to control one wire protocol RGB and RGBW leds like APA106, SK6812, WS2811, WS2812 and WS2813 that are commonly refered to as NeoPixels 
and two wire protocol RGB like Lpd8806 and APA102 commonly refered to as DotStars. Supports most Arduino platforms.
To install NeoPixelBus [library](https://github.com/Makuna/NeoPixelBus)

### Notes
* In this project for PubSubClient library, we set the #define MQTT_SOCKET_TIMEOUT to 4 insted of 15 in main.h file, and espClient.setTimeout(3000) in MQTT_init() function. To make sure that mqtt connection does not stop the main loop.
* To use MQ135 sensor with wifi must wiring it with ADC1 pin if it wiring to ADC2 a bproblem with wifi will apper. [ADC1 (9 channels, attached to GPIOs 32 - 39), and ADC2 (10 channels, attached to GPIOs 0, 2, 4, 12 - 15 and 25 - 27).](https://github.com/espressif/arduino-esp32/issues/102#issuecomment-295272351).
* The BH1750 board uses I2C for communication which requires two pins to communicate with the device. Configuring the I2C bus must be done in user code (not library code). This approach has been adopted so it can be done once and will better support the various options for different platforms.
* For PIR sensor there are two modes 
> 1. non-retriggering: The sensor pin does not stay on when moving in front of it but actually turns on and off every second or so. The jumper will be on L in this case.
> 2. retriggering: The sensor pin does stay on the entire time that something is moving. The jumper will be on H in this case.
> Refrance: https://learn.adafruit.com/pir-passive-infrared-proximity-motion-sensor/testing-a-pir
* For MICS-VZ-89TE library we didn't call the begin() function Because appMICS_VZ_89TE.begin just call  Wire.begin(); so we stop it as long as we call  Wire.begin() for another sensors.
* For Modbus RTU we use Serial2 

## Wiring
### NeoPixel
ESP32          -->     Lora <br>
pin 12 				   pin 12<br>

### sound sensor
ESP32          -->     Lora <br>
pin 33 (analog)	   pin 38 (analog)<br>
pin 32 (digital)		-		<br>

### FSP1000 sensor
ESP32          -->     Lora <br>
pin 36  --> 	  	   pin 36 <br>

### MQ135 sensor
ESP32          -->     Lora <br>
pin 34      --> 	   pin 37 <br>

### PRI sensor
ESP32          -->     Lora <br>
pin 35      --> 	   pin 39 <br>

### I2C sensors (BH1750- BMP180- ADXL345 - BME680)
ESP32           -->     Lora <br>
pin 21 (SDA)	-->     pin 21 (SDA)<br>
pin 22 (SCL)	-->     pin 22 (SCL)	<br>

### Modbus RTU
ESP32          -->     Lora <br>
pin 16 (rx)	   -->     pin 16 (rx)	<br>
pin 17 (tx)	   -->     pin 17 (tx)		<br>

for fan to control speed we use l298n driver : <br>
#### ESP32 connection with l298n :
ESP32          -->     L928N <br>
pin 25 (pwm)   --> pin 10 (input 3)	<br>	
pin 26         --> pin 12 (input 4)	<br>
VCC            --> pin 9  (vss) <br>
GND            --> pin 8 (gnd) <br>

#### l298n connection:
pin 13(output 3)      --> +ve line for fan <br>
pin 14(output 4)      --> -ve line for fan <br>
pin 4 (vs)            --> input +24 volt supply <br>


## How It Works

The sensors reads temperature, air quality, and gas pollution through the esp32 microcontroller. In low temperature degrees the RGB blue led will turn on and in normal degrees the Green one will turn on, and the Red led will turn on in high temperature degrees.<br>
Modbus TCP/RTU : the ESP32 will act as Modbus TCP server with UID=1 and PORT=502 and also as Modbus RTU server with slave id =1 .through modbus we will control the relay by setting or resetting coil (digital output) with address 100,also the esp32 modbus TCP/RTU server will include all sensors readings in holding registers starting with address 40000 and mapped as described [here](https://docs.google.com/spreadsheets/d/1Et5SVzg_V4alj_PMZCWwMpPG3bM-JVE8qzobnR2Pqj0/edit#gid=0).<br>
MQTT message will also control the relay. We have setup a Webserver on the ESP32 to configure the MQTT parameters:

   1. MQTT host name.
   2. Username.
   3. Password.
   4. Subscription topic
   5. Status topic
   6. On message
   7. Off message
   
 All this parameters saved in json file named "config".
 
We display:

	1. Firmware Version.
	2. WiFi Strength.
	3. MQTT Connection status.
	4. Mac Address for the controller.
	5. IP Address for the esp32 webserver.
	6. All sensors reading.
	
All this is done through the “control settings”, and "home" HTML pages, that’s hosted in ESP32 web server.
The sensors readings saved in struct reading, and from that structure we send the values to html page by json, and to mqtt topics, one topic for each sensor output.
The structure variables are:<br>
  int temprature <br>
  float light<br>
  int MQ135<br>
  float acc_x<br>
  float acc_y<br>
  float acc_z<br>
  bool PIR<br>
  int sound<br>
  float MICS_CO2<br>
  float MICS_VOC<br>
  float BME_Temprature<br>
  float BME_Pressure<br>
  float BME_Humidity<br>
  float BME_Gas<br>
  float BME_Altitude<br>
  float bosch_BME_Temprature<br> 
  float bosch_BME_Pressure<br> 
  float bosch_BME_Humidity<br> 
  float bosch_BME_Gas<br>
  float bosch_BME_iaq<br>
  float bosch_BME_iaqAccuracy<br> 
  float bosch_BME_staticIaq<br>
  float bosch_BME_co2Equivalent<br>
  float bosch_BME_breathVocEquivalent<br>
  int FSP_Pressure<br>