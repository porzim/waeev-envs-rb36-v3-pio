/****************************************************************************************
 * FileName   :	lora.h
 * Author     :	The-DIY-Life-co.
 * Created on : Aug 11, 2020
 * Description: the header file to use lora
 ****************************************************************************************/
#ifndef LORA_H
#define LORA_H

/*************************************** libraries **************************************/
#include <Arduino.h>
#include <SPI.h>
#include "main.h"
#ifdef C_LORA
#include <lmic.h>
#include <hal/hal.h>



/******************************* extern global variables ********************************/
static osjob_t sendjob;


/********************************* function prototypes **********************************/
void onEvent (ev_t ev);
void do_send(osjob_t* j);

/****************************** extern global class objects *****************************/


/****************************** structures, unions, enums *******************************/
#endif /* C_LORA */

#endif /* LORA_H */
