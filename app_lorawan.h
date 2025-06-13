#ifndef APP_LORAWAN_H
#define APP_LORAWAN_H

#include "LoRaWan_APP.h"
#include "main.h"

#ifdef lora_beelan

void handleLora();
void sendLoraPacket(uint8_t );

#endif
#endif