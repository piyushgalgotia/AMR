#! /bin/bash

# 2. Setup can0
sudo sdc-uart-cfg -s
sudo ip link set can0 type can bitrate 250000 restart-ms 100 #dbitrate 2000000 berr-reporting on fd on restart-ms 100
sudo ip link set can0 up
# sudo ifconfig can1 txqueuelen 10000
#cansend can0 209#00.00.00.00.00.00.01.00 (Down)
#cansend can0 209#01.00.00.00.00.00.00.00 (Up)
#cansend can0 209#00.00.01.00.00.00.00.00 (Stop)
#candump can0 > media/nvidia/writable/home/ishan/can_log.txt

sudo sysctl net.ipv4.ipfrag_time=3
sudo sysctl net.ipv4.ipfrag_high_thresh=134217728     # (128 MB)
sudo chmod 777 /dev/ttyUSB0

for cpu in /sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_max_freq; do
    echo 3000000 | sudo tee "$cpu"
done


# cansend can1 000#0105
# cansend can1 605#2B40600006000000
# cansend can1 605#2B40600007000000
# cansend can1 605#2B4060000F000000

# cansend can1 000#0104
# cansend can1 604#2B40600006000000
# cansend can1 604#2B40600007000000
# cansend can1 604#2B4060000F000000