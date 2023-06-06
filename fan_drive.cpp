#include "fan_drive.h"
#include <Arduino.h>

#include"main.h"
#ifdef fan_drive

int fan_speed;
int first_start = 0;
void fan_drive_init()
{
    // All motor control pins are outputs
    pinMode(In4, OUTPUT);
    pinMode(In3, OUTPUT);

    // configure PWM functionalitites
    ledcSetup(ledChannel, freq, resolution);

    // attach the channel to the In3 to be controlled
    ledcAttachPin(In3, ledChannel);
	
    ledcWrite(ledChannel, 255);
    digitalWrite(In4, LOW);
    //set_relay_on();
    //control(35);


}
void goStraight()
{
    //PWM Value varries from 0 to 1023 
    ledcWrite(ledChannel, fan_speed); 
    digitalWrite(In4, LOW); //changed LOW with HIGH to start at first on
    // another speed 
    //   delay(6000);
    //   ledcWrite(ledChannel,819);

}

 void control(int l_fan_speed){
    if(l_fan_speed >= 0 && l_fan_speed <= 100)
    {
        if(!l_fan_speed)
            set_relay_off();
     else 
            set_relay_on();
        fan_speed = l_fan_speed * 1.67 * 255/100;
    }
    else if(l_fan_speed<0)
    {
        fan_speed=0;
        set_relay_off();
    }
    else if(l_fan_speed>100)
    {
        fan_speed=255;
        set_relay_on();
    }     
 }
 #endif
