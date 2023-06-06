#ifndef FAN_DRIVE_H_
#define FAN_DRIVE_H_

//Motor Connections
//Change this if you wish to use another diagram
#define In3  18
#define In4  26
//int fan_speed;
// setting PWM properties
const int freq = 5000;
const int ledChannel = 0;
const int resolution = 8; //Resolution 8, 10, 12, 15
void fan_drive_init();
void goStraight(); 


#endif
