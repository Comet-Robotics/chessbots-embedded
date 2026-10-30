platformio run

platformio run --target upload --upload-port 192.168.1.224 & # Robot 2
platformio run --target upload --upload-port 192.168.1.228 & # Robot 5 / 27 / 13
platformio run --target upload --upload-port 192.168.1.222 & # Robot 6
platformio run --target upload --upload-port 192.168.1.191 & # Robot 12

wait