/****************************************************************************************
 * FileName   :	wifi_manager_parameters.h
 * Author     :	The-DIY-Life-co.
 * Created on : Aug 11, 2020
 * Description: the header file to use wifi_manager parameters with SPIFFS
 ****************************************************************************************/
#ifndef wifi_manager_parameters_H
#define wifi_manager_parameters_H

/*************************************** libraries **************************************/
#include <SPIFFS.h>         /* library to read and save FS parameters */

/********************************* function prototypes **********************************/


void WiFiManagerSetup( void );
void setup_wifi(void);

/******************************* extern global variables ********************************/
extern char mqtt_server[40];
extern char user_name[20];
extern char user_password[20];
extern char baud_rate[6];
extern char parity[10];
extern char slave_id[2];
extern bool shouldSaveConfig;

/****************************** extern global class objects *****************************/


/****************************** structures, unions, enums *******************************/


#endif /* wifi_manager_parameters_H */
