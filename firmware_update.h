#ifndef FIRMWARE_UPDATE_H_
#define FIRMWARE_UPDATE_H_


#define CHECK_FOR_UPDATE_TIME_SPAN 900000           // 15 mins
//#define CHECK_FOR_UPDATE_REQUEST_TIME_SPAN 120000   //120000 2 mins

char *getOtaServerName(void);
void fw_update_periodic_handler(void);
void get_latest_fw_version_periodic_handler (void);
void firmware_update(void);
bool initClientForFwUpdate(void);

#endif
