
unison -batch  ssh://hend@178.128.192.76/Arduino/esp32_air_sanitizer/ ../

ssh hend@178.128.192.76 << END_OF_SSH
cd Arduino/esp32_air_sanitizer/
arduino-cli compile  --build-path ~/temp --fqbn espressif:esp32:nodemcu-32s esp32_air_sanitizer.ino
rm esp32_air_sanitizer.ino.espressif.esp32.nodemcu-32s.elf
END_OF_SSH

unison -batch  ssh://hend@178.128.192.76/Arduino/esp32_air_sanitizer/ ../
