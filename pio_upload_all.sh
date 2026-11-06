platformio run
ips=$(nmap -sn 192.168.1.0/24 | grep esp32s2 | grep -oP "[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+")
for n in $ips
do
    echo $n
    platformio run --target upload --upload-port $n &
done

wait