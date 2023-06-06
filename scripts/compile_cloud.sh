rsync -r --exclude-from=exclude.txt --delete ../ amr@dev-diylife.co:/mnt/vol/amr/Arduino/esp32airsanitizer -v
ssh -tt amr@dev-diylife.co << END_OF_SSH
cd /mnt/vol/amr/Arduino/esp32airsanitizer/
arduino-cli compile  --fqbn esp32:esp32:esp32doit-devkit-v1 esp32_air_sanitizer.ino
#arduino-cli compile --fqbn esp32:esp32:heltec_wifi_lora_32_V2 esp32_air_sanitizer.ino
exit
END_OF_SSH

scp amr@dev-diylife.co:/mnt/vol/amr/Arduino/esp32airsanitizer/esp32_air_sanitizer.ino.esp32.esp32.esp32doit-devkit-v1.bin hs@172.21.10.14:temp/waeev_mqtt_topics/
#scp amr@dev-diylife.co:/mnt/vol/amr/Arduino/esp32airsanitizer/esp32_air_sanitizer.ino.esp32.esp32.heltec_wifi_lora_32_V2.bin hs@172.21.10.12:temp/ahu_config/ahu.bin

#
#scp amr@dev-diylife.co:/mnt/vol/amr/Arduino/esp32airsanitizer/esp32_air_sanitizer.ino.esp32.esp32.esp32doit-devkit-v1*.bin .
#scp amr@dev-diylife.co:/mnt/vol/amr/Arduino/esp32airsanitizer/esp32_air_sanitizer.ino.esp32.esp32.heltec_wifi_lora_32_V2*.bin .



# send to hadron ubuntu machine
#scp esp32_air_sanitizer.ino.esp32.esp32.esp32doit-devkit-v1.bin hs@172.21.10.12:temp/waeev_mqtt_topics/
#scp esp32_air_sanitizer.ino.esp32.esp32.heltec_wifi_lora_32_V2*.bin  hs@172.21.10.12:temp/fan_control/

#scp esp32_air_sanitizer.ino.esp32.esp32.heltec_wifi_lora_32_V2.bin  hs@172.21.10.12:temp/ahu_config/ahu.bin