/****************************************************************************************
 * FileName   :	lora_beelan.h
 * Author     :	The-DIY-Life-co.
 * Created on : Aug 20, 2020
 * Description: the header file to use wifi_manager parameters with SPIFFS
 ****************************************************************************************/
#ifndef LORA_BEELAN_H
#define LORA_BEELAN_H

#include "main.h"

#ifdef C_LORA
/*************************************** libraries **************************************/
#include <lorawan.h>       /* library to use lora */

/********************************* function prototypes **********************************/


void lora_init();
void lora_handle();
void sendLoraPacket(uint8_t);
void handleLoraRx(void);


/****************************** extern global class objects *****************************/


/****************************** structures, unions, enums *******************************/

#endif
#endif
