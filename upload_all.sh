
python3 -m esptool \
--port /dev/ttyUSB0 \
--baud 921600 \
--before default_reset --after hard_reset \
write_flash \
0xe000 boot_app0.bin \
0x1000 bootloader_dio_80m.bin \
0x10000 wall_sensor.bin \
0x8000 wall.partitions.bin \
0x290000 spiffs.img
