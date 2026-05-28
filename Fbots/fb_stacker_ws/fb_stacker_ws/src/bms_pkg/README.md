# HOW TO SETUP RASPBERRY PI 5 WITH WAVESHARE CAN HAT ON UBUNTU 24.04
1. Open terminal and run 
 ```
     sudo apt install libbcm2835-dev
     pip3 install adafruit-circuitpython-mcp2515
     sudo raspi-config
 ```
2. Now navigate to INTERFACE OPTIONS and enable SPI
3. Now run the command `cd /boot/firmware/`
4. Open the config.txt file `sudo nano config.txt`
5. Now in the file under the line `dtparam=spi=on`
write the following:
    `dtoverlay=mcp2515-can0,oscillator=12000000,interrupt=25,spimaxfrequency=2000000`
   
    press `ctrl + O` to save and `ctrl + X` to exit nano
7. Perform `sudo reboot`
8. After reboot open terminal and run command `sudo apt-get install can-utils`
9. Run command `pip3 install python-can` ((**optional**) if you want to use can data in python)
8. Then run `sudo ip link set can0 up type can bitrate 250000` - change the bitrate according to need.
9. Now check if can0 was initialized `ifconfig can0`
10. To check the incomming data run the command `python3 -m python_can_viewer`

## TO PUBLISH BATTERY DATA ON TOPIC bms
1. After cloning this package repo in the src folder of your workspace
2. Open terminal in your workspace and run the command `colcon build --packages-select bms_pkg`
3. After building, in terminal run command `ros2 run bms_pkg bms_node`
4. Open in another terminal, source and install in workspace and then echo the topic using `ros2 topic echo /bms`
