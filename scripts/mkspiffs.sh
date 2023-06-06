#~/bin/mkspiffs  -d 5 -c ../data -b 4096 -p 256 -s 1507328 ./wall_sensorFS.img
~/bin/mkspiffs  -d 5 -c ../data_waeev -b 4096 -p 256 -s 1507328 ./waeev_boardFS.img
#~/bin/mkspiffs  -d 5 -c ../data -b 4096 -p 256 -s 1638400 ./waeev_boardFS.img
#~/bin/mkspiffs  -d 5 -c ../data_ahu -b 4096 -p 256 -s 1638400 ./ahu_sensorFS.img

#scp ./wall_sensorFS.img adminuser@d-hybrid.com:
#scp ./waeev_boardFS.img adminuser@d-hybrid.com:
#scp ./ahu_sensorFS.img adminuser@d-hybrid.com:

#scp ./ahu_sensorFS.img hs@172.21.10.12:temp/ahu_config/spiffs.img


scp ./waeev_boardFS.img hs@172.21.10.14:temp/waeev_mqtt_topics/waeev_boardFS.img