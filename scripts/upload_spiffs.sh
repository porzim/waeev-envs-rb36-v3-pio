~/bin/mkspiffs  -d 5 -c ../data -b 4096 -p 256 -s 1507328 ../spiffs.img

esptool.py \
--port /dev/ttyUSB0 \
--baud 921600 \
--before default_reset --after hard_reset \
write_flash \
0x290000 ../spiffs.img