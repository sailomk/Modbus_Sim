#!/usr/bin/env python3
"""
Modbus RTU Simulator สำหรับใช้งานกับ Virtual Serial Port
ใช้ PyModbus 3.8.6
"""

import logging
import time
import threading
import math
import argparse
from pymodbus.server import StartSerialServer
try:
    from pymodbus.server import StartTcpServer
except Exception:
    StartTcpServer = None
from pymodbus.device import ModbusDeviceIdentification
from pymodbus.datastore import ModbusSequentialDataBlock
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext
# Note: ModbusRtuFramer location/usage changed in pymodbus 3.x; omit explicit framer

# ตั้งค่า logging
logging.basicConfig()
log = logging.getLogger()
log.setLevel(logging.DEBUG)

class ModbusRTUSimulator:
    # Available patterns for input register generation
    PATTERNS = ['sine', 'pulse', 'increment', 'decrement', 'triangle', 'sawtooth', 'random', 'constant']
    
    def __init__(self, port='/tmp/vmodem1', slave_id=1, num_devices=1, pattern='sine'):
        self.port = port
        self.slave_id = slave_id
        self.num_devices = num_devices
        self.pattern = pattern
        self.context = self._create_datastore()
        self._updater_started = False
        self._pattern_state = {}  # Track pattern state per device
        
    def _create_datastore(self):
        """สร้าง Modbus data store สำหรับหลาย devices"""
        slaves = {}
        
        # สร้าง context สำหรับแต่ละอุปกรณ์ (device)
        for dev_id in range(self.slave_id, self.slave_id + self.num_devices):
            # Coils (0xxxx) - 100 coils
            coils = ModbusSequentialDataBlock(0, [False] * 100)
            coils.setValues(0, [True] * 5)
            
            # Discrete Inputs (1xxxx) - 100 inputs
            discrete_inputs = ModbusSequentialDataBlock(0, [False] * 100)
            discrete_inputs.setValues(0, [True, False, True, False, True])
            
            # Holding Registers (4xxxx) - 100 registers
            holding_registers = ModbusSequentialDataBlock(0, [0] * 100)
            registers_data = [
                100 + dev_id, 200 + dev_id, 300 + dev_id, 400 + dev_id, 500 + dev_id,
                1234 + dev_id, 5678 + dev_id, 9999 + dev_id, 1111 + dev_id, 2222 + dev_id,
                0x1234 + dev_id, 0xABCD + dev_id, 0x5678 + dev_id, 0x9ABC + dev_id,
                1000 + dev_id, 2000 + dev_id, 3000 + dev_id, 4000 + dev_id, 5000 + dev_id
            ]
            holding_registers.setValues(0, registers_data)
            
            # Input Registers (3xxxx) - 100 registers
            input_registers = ModbusSequentialDataBlock(0, [0] * 100)
            input_registers.setValues(0, [
                25 + dev_id, 26 + dev_id, 27 + dev_id, 28 + dev_id, 29 + dev_id,
                1013 + dev_id, 1014 + dev_id, 1015 + dev_id, 1016 + dev_id, 1017 + dev_id,
                60 + dev_id, 61 + dev_id, 62 + dev_id, 63 + dev_id, 64 + dev_id
            ])
            
            # สร้าง slave context สำหรับ device นี้
            store = ModbusSlaveContext(
                di=discrete_inputs,
                co=coils,
                hr=holding_registers,
                ir=input_registers
            )
            slaves[dev_id] = store
        
        context = ModbusServerContext(slaves=slaves, single=False)
        return context
    
    def _generate_pattern_value(self, dev_id, pattern_type, reg_index):
        """Generate value based on selected pattern.
        
        Args:
            dev_id: device/slave ID
            pattern_type: 'sine', 'pulse', 'increment', 'decrement', 'triangle', 'sawtooth', 'random', 'constant'
            reg_index: register index being updated
        
        Returns:
            integer value (0-65535 for Modbus registers)
        """
        if dev_id not in self._pattern_state:
            self._pattern_state[dev_id] = {'counter': 0, 'time_start': time.time()}
        
        state = self._pattern_state[dev_id]
        state['counter'] += 1
        elapsed = time.time() - state['time_start']
        
        if pattern_type == 'sine':
            # Sine wave: 400-600 range
            return int(math.sin(elapsed) * 100 + 500)
        
        elif pattern_type == 'pulse':
            # Pulse: high (1000) for 1 sec, low (100) for 1 sec
            return 1000 if (int(elapsed) % 2) == 0 else 100
        
        elif pattern_type == 'increment':
            # Increment: 0->100->200->...->10000->0
            return (state['counter'] * 10) % 10000
        
        elif pattern_type == 'decrement':
            # Decrement: 10000->9900->...->100->0->10000
            return 10000 - ((state['counter'] * 10) % 10000)
        
        elif pattern_type == 'triangle':
            # Triangle wave: 0->1000->0->1000...
            period = 100
            pos = (state['counter'] % period)
            if pos < period // 2:
                return int((pos / (period // 2)) * 1000)
            else:
                return int(((period - pos) / (period // 2)) * 1000)
        
        elif pattern_type == 'sawtooth':
            # Sawtooth: 0->1000->0->1000...
            return (state['counter'] * 10) % 1001
        
        elif pattern_type == 'random':
            # Random: pseudo-random values based on time
            import random
            random.seed(int(elapsed * 100) + dev_id + reg_index)
            return random.randint(100, 2000)
        
        else:  # constant or unknown
            # Static value based on device and register
            return 500 + dev_id * 10 + reg_index
    
    def setup_device_info(self):
        """ตั้งค่าข้อมูลอุปกรณ์"""
        identity = ModbusDeviceIdentification()
        identity.VendorName = 'Modbus Simulator'
        identity.ProductCode = 'RTU-SIM'
        identity.VendorUrl = 'http://github.com/modbus-sim'
        identity.ProductName = 'Modbus RTU Simulator'
        identity.ModelName = 'RTU-SIM-V1'
        identity.MajorMinorRevision = '1.0'
        return identity
    
    def update_register_demo(self):
        """ฟังก์ชันสาธิตการอัปเดตค่า registers แบบไดนามิก"""
        if self._updater_started:
            return

        def update_loop():
            while True:
                try:
                    # อัปเดตทุก device (slave)
                    for dev_id in range(self.slave_id, self.slave_id + self.num_devices):
                        context = self.context[dev_id]
                        
                        # อัปเดต input register 0 และ 1 ตามรูปแบบที่เลือก
                        value0 = self._generate_pattern_value(dev_id, self.pattern, 0)
                        value1 = self._generate_pattern_value(dev_id, self.pattern, 1)
                        context.setValues(3, 0, [value0])
                        context.setValues(3, 1, [value1])
                        context.setValues(4, 0, [value0])
                        context.setValues(4, 1, [value1])
                        # อัปเดต coil 0 ให้ toggle ทุก 2 วินาที
                        coil_value = context.getValues(1, 0, count=1)[0]
                        context.setValues(1, 0, [not coil_value])
                    
                    time.sleep(2)
                except Exception as e:
                    log.error(f"Error in update loop: {e}")
                    time.sleep(5)
        
        thread = threading.Thread(target=update_loop, daemon=True)
        thread.start()
        self._updater_started = True
    
    def start(self):
        """เริ่มต้น Modbus RTU Server"""
        identity = self.setup_device_info()
        
        print("=" * 60)
        print("Modbus RTU Simulator v1.0")
        print("=" * 60)
        print(f"Port: {self.port}")
        print(f"Number of Devices: {self.num_devices}")
        print(f"Slave IDs: {self.slave_id} - {self.slave_id + self.num_devices - 1}")
        print(f"Baudrate: 19200")
        print(f"Data bits: 8")
        print(f"Stop bits: 1")
        print(f"Parity: N")
        print("-" * 60)
        print("Dynamic Values (for each device):")
        print("  • Input Register 0: Counter (เพิ่มทุก 2 วินาที)")
        print("  • Input Register 1: Sine wave (400-600)")
        print("  • Coil 0: Toggle ทุก 2 วินาที")
        print("-" * 60)
        print("Initial Values (per device):")
        print("  • Coils 0-4: ON")
        print("  • Holding Registers 0-4: [100+ID, 200+ID, 300+ID, 400+ID, 500+ID]")
        print("  • Input Registers 0-4: [25+ID, 26+ID, 27+ID, 28+ID, 29+ID]")
        print("  • Discrete Inputs 0-4: [1, 0, 1, 0, 1]")
        print("-" * 60)
        print("Available Address Spaces (0-based):")
        print("  • Coils (FC01, FC05, FC15): 0-99")
        print("  • Discrete Inputs (FC02): 0-99")
        print("  • Holding Registers (FC03, FC06, FC16): 0-99")
        print("  • Input Registers (FC04): 0-99")
        print("=" * 60)
        print("\nStarting server... Press Ctrl+C to stop\n")
        
        # เริ่มการอัปเดตค่าอัตโนมัติ
        self.update_register_demo()
        # เริ่ม server (serial)
        StartSerialServer(
            context=self.context,
            identity=identity,
            port=self.port,
            baudrate=19200,
            bytesize=8,
            parity='N',
            stopbits=1,
            timeout=1
        )

    def start_tcp(self, host='127.0.0.1', port=5020):
        """Start a Modbus TCP server for local testing."""
        if StartTcpServer is None:
            raise RuntimeError("StartTcpServer not available in pymodbus installation")

        identity = self.setup_device_info()

        print(f"Starting Modbus TCP Simulator on {host}:{port}")
        # start updater once
        self.update_register_demo()

        # Start TCP server (will block)
        StartTcpServer(
            context=self.context,
            identity=identity,
            address=(host, port)
        )

    def start_both(self, tcp_host='127.0.0.1', tcp_port=5020):
        """Start both Serial and TCP servers concurrently for testing.

        Runs both servers in background threads and keeps the main thread alive
        so Ctrl+C can stop the process.
        """
        identity = self.setup_device_info()

        print(f"Starting both Serial ({self.port}) and TCP ({tcp_host}:{tcp_port}) servers")

        # ensure updater runs once
        self.update_register_demo()

        # Serial server thread
        def run_serial():
            StartSerialServer(
                context=self.context,
                identity=identity,
                port=self.port,
                baudrate=9600,
                bytesize=8,
                parity='N',
                stopbits=1,
                timeout=1
            )

        # TCP server thread
        def run_tcp():
            if StartTcpServer is None:
                print("StartTcpServer not available; TCP server will not start")
                return
            StartTcpServer(
                context=self.context,
                identity=identity,
                address=(tcp_host, tcp_port)
            )

        t1 = threading.Thread(target=run_serial, daemon=True)
        t2 = threading.Thread(target=run_tcp, daemon=True)
        t1.start()
        t2.start()

        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print("\n\nBoth servers stopped by user")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description='Modbus RTU/TCP Simulator')
    parser.add_argument('--mode', choices=['serial', 'tcp', 'both'], default='serial', help='server mode')
    parser.add_argument('--serial-port', default='/tmp/vmodem1', help='serial device path')
    parser.add_argument('--baudrate', type=int, default=19200, help='serial baudrate')
    parser.add_argument('--tcp-host', default='127.0.0.1', help='TCP host to bind')
    parser.add_argument('--tcp-port', type=int, default=5020, help='TCP port to bind')
    parser.add_argument('--slave-id', type=int, default=1, help='Starting slave id (default: 1)')
    parser.add_argument('--num-devices', type=int, default=1, help='Number of devices to simulate (default: 1)')
    parser.add_argument('--pattern', choices=ModbusRTUSimulator.PATTERNS, default='sine', 
                        help=f'Pattern for input registers: {", ".join(ModbusRTUSimulator.PATTERNS)} (default: sine)')

    args = parser.parse_args()

    if args.mode == 'serial':
        simulator = ModbusRTUSimulator(port=args.serial_port, slave_id=args.slave_id, num_devices=args.num_devices, pattern=args.pattern)
        try:
            simulator.start()
        except KeyboardInterrupt:
            print("\n\nSimulator stopped by user")
        except Exception as e:
            print(f"\nError: {e}")
    elif args.mode == 'tcp':
        simulator = ModbusRTUSimulator(port=f"{args.tcp_host}:{args.tcp_port}", slave_id=args.slave_id, num_devices=args.num_devices, pattern=args.pattern)
        try:
            simulator.start_tcp(host=args.tcp_host, port=args.tcp_port)
        except KeyboardInterrupt:
            print("\n\nTCP Simulator stopped by user")
        except Exception as e:
            print(f"\nError: {e}")
    else:  # both
        simulator = ModbusRTUSimulator(port=args.serial_port, slave_id=args.slave_id, num_devices=args.num_devices, pattern=args.pattern)
        try:
            simulator.start_both(tcp_host=args.tcp_host, tcp_port=args.tcp_port)
        except KeyboardInterrupt:
            print("\n\nBoth servers stopped by user")
        except Exception as e:
            print(f"\nError: {e}")