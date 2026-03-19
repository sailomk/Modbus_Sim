-Due to use socat to create a virutal serial port so it supports only Linux/MAC in serial port
-Support TCP for only TCP mode
-The serial port are  /tmp/vmodem1 as client , /tmp/vmodem2 for master to connect
Libraly
pymodbus 3.8.6

How to run  
./run_modbus_sim.sh --mode tcp --tcp-port 5020 --num-devices 4 --pattern triangle -update-rate 1000 --pattern-period 30

