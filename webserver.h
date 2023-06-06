#ifndef WEBSERVER_H_
#define WEBSERVER_H_
void notFound(AsyncWebServerRequest *request);
void get_parameters(AsyncWebServerRequest *request);
void get_settings(AsyncWebServerRequest *request);
void set_settings(AsyncWebServerRequest *request);
void get_sensors_reading(AsyncWebServerRequest *request);
void handlelogo(AsyncWebServerRequest *request);
void reset_controller(AsyncWebServerRequest *request);
#ifdef fan_drive
void handleControl(AsyncWebServerRequest *request);
void handleControlPost(AsyncWebServerRequest *request);
#endif
#endif
