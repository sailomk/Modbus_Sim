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
import sys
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
#print(sys.modules.keys())

class ModbusRTUSimulator:
    # Available patterns for input register generation
    PATTERNS = ['sine', 'pulse', 'increment', 'decrement', 'triangle', 'sawtooth', 'random', 'constant']
    
    def __init__(self, port='/tmp/vmodem1', slave_id=1, num_devices=1, pattern='sine', 
                 update_rate_ms=100, pattern_period_sec=60):
        self.port = port
        self.slave_id = slave_id
        self.num_devices = num_devices
        self.pattern = pattern
        self.update_rate_ms = update_rate_ms
        self.pattern_period_sec = pattern_period_sec  # ระยะเวลาครบ 1 cycle (วินาที)
        self.context = self._create_datastore()
        self._updater_started = False
        self._pattern_state = {}  # Track pattern state per device
        self._running = False
        
        # Pre-calculate values สำหรับ fast update
        self._precomputed_values = {}
        self._precompute_values()
        
    def _precompute_values(self):
        """Pre-calculate values for faster access when using fast update rates"""
        if self.update_rate_ms < 50:  # Only pre-compute for very fast rates
            if self.pattern in ['sine', 'triangle', 'sawtooth']:
                # Pre-compute 1000 values ล่วงหน้า
                self._precomputed_values[self.pattern] = []
                for i in range(1000):
                    self._precomputed_values[self.pattern].append(
                        self._generate_pattern_value(1, self.pattern, i, use_precomputed=False)
                    )
    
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
    
    def _generate_pattern_value(self, dev_id, pattern_type, reg_index, use_precomputed=True):
        """Generate value based on selected pattern with specified period.
        
        Args:
            dev_id: device/slave ID
            pattern_type: 'sine', 'pulse', 'increment', 'decrement', 'triangle', 'sawtooth', 'random', 'constant'
            reg_index: register index being updated
            use_precomputed: use pre-computed values if available
        
        Returns:
            integer value (0-65535 for Modbus registers)
        """
        if dev_id not in self._pattern_state:
            self._pattern_state[dev_id] = {
                'counter': 0, 
                'time_start': time.time(),
                'perf_start': time.perf_counter(),  # สำหรับ high-speed
                'cycle_start': time.time()  # ใช้สำหรับนับรอบ pattern
            }
        
        state = self._pattern_state[dev_id]
        state['counter'] += 1
        
        # คำนวณ elapsed time ภายใน 1 cycle
        if self.pattern_period_sec > 0:
            # ใช้ modulo เพื่อให้ cycle ซ้ำทุก period
            elapsed = (time.time() - state['cycle_start']) % self.pattern_period_sec
            # Normalize เป็น 0-1 สำหรับการคำนวณ pattern
            t = elapsed / self.pattern_period_sec
        else:
            # ถ้า period = 0 ให้ใช้ elapsed time ปกติ (ไม่มี cycle)
            elapsed = time.time() - state['time_start']
            t = 0  # ไม่ได้ใช้
        
        # ใช้ perf_counter สำหรับ high-speed update (แต่ยังคง cycle ด้วย time.time)
        if self.update_rate_ms < 50 and self.pattern_period_sec <= 0:
            elapsed_high = time.perf_counter() - state['perf_start']
        else:
            elapsed_high = elapsed
        
        # ใช้ pre-computed values ถ้ามีและต้องการ
        if use_precomputed and pattern_type in self._precomputed_values:
            idx = (state['counter'] // max(1, self.update_rate_ms // 10)) % 1000
            return self._precomputed_values[pattern_type][idx]
        
        if pattern_type == 'sine':
            # Sine wave: 400-600 range
            # ใช้ t สำหรับ cycle length control
            if self.pattern_period_sec > 0:
                # คาบการแกว่ง = pattern_period_sec วินาที
                return int(math.sin(t * 2 * math.pi) * 100 + 500)
            else:
                # คาบการแกว่งขึ้นกับ update rate
                freq_mult = 2.0 if self.update_rate_ms >= 100 else 20.0
                return int(math.sin(elapsed_high * freq_mult) * 100 + 500)
        
        elif pattern_type == 'pulse':
            # Pulse: high (1000) for half cycle, low (100) for half cycle
            if self.pattern_period_sec > 0:
                return 1000 if t < 0.5 else 100
            else:
                period_div = 2.0 if self.update_rate_ms >= 100 else 20.0
                return 1000 if (int(elapsed_high * period_div) % 2) == 0 else 100
        
        elif pattern_type == 'increment':
            # Increment: เพิ่มขึ้นเรื่อยๆ จนครบ cycle แล้ว reset
            if self.pattern_period_sec > 0:
                # เพิ่มจาก 0 ถึง 10000 ใน 1 cycle
                return int(t * 10000)
            else:
                inc_rate = 2 if self.update_rate_ms >= 100 else 5
                return (state['counter'] * inc_rate) % 10000
        
        elif pattern_type == 'decrement':
            # Decrement: ลดลงเรื่อยๆ จาก 10000 ถึง 0 ใน 1 cycle
            if self.pattern_period_sec > 0:
                return int(10000 - (t * 10000))
            else:
                dec_rate = 2 if self.update_rate_ms >= 100 else 5
                return 10000 - ((state['counter'] * dec_rate) % 10000)
        
        elif pattern_type == 'triangle':
            # Triangle wave: 0->1000->0 ใน 1 cycle
            if self.pattern_period_sec > 0:
                if t < 0.5:
                    return int((t / 0.5) * 1000)  # 0->1000
                else:
                    return int(((1 - t) / 0.5) * 1000)  # 1000->0
            else:
                period = 50
                pos = (state['counter'] // 2) % period
                if pos < period // 2:
                    return int((pos / (period // 2)) * 1000)
                else:
                    return int(((period - pos) / (period // 2)) * 1000)
        
        elif pattern_type == 'sawtooth':
            # Sawtooth: 0->1000 ใน 1 cycle แล้ว reset
            if self.pattern_period_sec > 0:
                return int(t * 1000)
            else:
                return ((state['counter'] // 2) * 2) % 1001
        
        elif pattern_type == 'random':
            # Random: ค่าสุ่มเปลี่ยนทุกครั้ง
            import random
            if self.pattern_period_sec > 0:
                # ใช้ t เป็น seed เพื่อให้ค่าซ้ำทุก cycle
                random.seed(int(t * 1000) + dev_id + reg_index)
            else:
                random.seed(int(elapsed_high * 100) + dev_id + reg_index)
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
    
    def _fast_update_loop(self):
        """Update loop สำหรับความเร็วสูง (< 50ms)"""
        target_interval = self.update_rate_ms / 1000.0
        next_time = time.perf_counter() + target_interval
        
        # จำนวน registers ที่จะอัปเดต
        num_regs = 5  # อัปเดต 5 registers
        
        while self._running:
            try:
                # อัปเดตทุก device
                for dev_id in range(self.slave_id, self.slave_id + self.num_devices):
                    context = self.context[dev_id]
                    
                    # Batch update หลาย registers
                    values = []
                    for reg in range(num_regs):
                        val = self._generate_pattern_value(dev_id, self.pattern, reg)
                        values.append(val)
                    
                    # อัปเดต input registers
                    context.setValues(3, 0, values[:num_regs])
                    
                    # อัปเดต holding registers
                    context.setValues(4, 0, values[:num_regs])
                    
                    # อัปเดต coil 0 ทุกครั้ง
                    coil_value = context.getValues(1, 0, count=1)[0]
                    context.setValues(1, 0, [not coil_value])
                
                # รอจนถึงเวลาที่กำหนด
                sleep_time = next_time - time.perf_counter()
                if sleep_time > 0:
                    time.sleep(sleep_time)
                else:
                    # ถ้า晚了 ให้ skip ทันที
                    pass
                
                next_time += target_interval
                
            except Exception as e:
                log.error(f"Error in fast update loop: {e}")
                time.sleep(0.001)
    
    def _normal_update_loop(self):
        """Update loop ปกติสำหรับความเร็ว 100ms"""
        target_interval = self.update_rate_ms / 1000.0
        
        while self._running:
            try:
                loop_start = time.perf_counter()
                
                # อัปเดตทุก device
                for dev_id in range(self.slave_id, self.slave_id + self.num_devices):
                    context = self.context[dev_id]
                    
                    # อัปเดต input register 0 และ 1
                    value0 = self._generate_pattern_value(dev_id, self.pattern, 0)
                    value1 = self._generate_pattern_value(dev_id, self.pattern, 1)
                    context.setValues(3, 0, [value0])
                    context.setValues(3, 1, [value1])
                    context.setValues(4, 0, [value0])
                    context.setValues(4, 1, [value1])
                    
                    # อัปเดต coil 0 ทุกครั้ง
                    coil_value = context.getValues(1, 0, count=1)[0]
                    context.setValues(1, 0, [not coil_value])
                
                # คำนวณเวลาที่ใช้และรอให้ครบ interval
                elapsed = time.perf_counter() - loop_start
                sleep_time = target_interval - elapsed
                
                if sleep_time > 0:
                    time.sleep(sleep_time)
                else:
                    # ถ้าใช้เวลาเกิน interval ให้ record ไว้
                    log.debug(f"Update loop took {elapsed*1000:.1f}ms (>={target_interval*1000}ms)")
                    
            except Exception as e:
                log.error(f"Error in update loop: {e}")
                time.sleep(0.1)
    
    def update_register_demo(self):
        """ฟังก์ชันสาธิตการอัปเดตค่า registers แบบไดนามิก"""
        if self._updater_started:
            return

        self._running = True
        
        # เลือก update loop ตามความเร็ว
        if self.update_rate_ms < 50:
            thread = threading.Thread(target=self._fast_update_loop, daemon=True)
            log.info(f"Using fast update loop for {self.update_rate_ms}ms")
        else:
            thread = threading.Thread(target=self._normal_update_loop, daemon=True)
            log.info(f"Using normal update loop for {self.update_rate_ms}ms")
        
        thread.start()
        self._updater_started = True
    
    def start(self, baudrate=9600):
        """เริ่มต้น Modbus RTU Server"""
        identity = self.setup_device_info()
        
        print("=" * 70)
        print("Modbus RTU Simulator v1.0 - with Pattern Period Control")
        print("=" * 70)
        print(f"Port: {self.port}")
        print(f"Baudrate: {baudrate}")
        print(f"Update Rate: {self.update_rate_ms}ms ({1000/self.update_rate_ms:.1f} Hz)")
        print(f"Number of Devices: {self.num_devices}")
        print(f"Slave IDs: {self.slave_id} - {self.slave_id + self.num_devices - 1}")
        print(f"Pattern: {self.pattern}")
        
        if self.pattern_period_sec > 0:
            print(f"Pattern Period: {self.pattern_period_sec} seconds per cycle")
            # แสดงความถี่ของ pattern
            freq = 1.0 / self.pattern_period_sec
            print(f"Pattern Frequency: {freq:.4f} Hz")
        else:
            print("Pattern Period: continuous (no cycle)")
        
        # แสดง warning ถ้า update rate เร็วเกินไปสำหรับ baudrate 9600
        if baudrate <= 9600 and self.update_rate_ms < 100:
            print(f"⚠️  Warning: Update rate {self.update_rate_ms}ms may be too fast for {baudrate} baudrate")
            print(f"   Recommended: --update-rate 200 or higher for {baudrate} baudrate")
        
        print("-" * 70)
        print("Dynamic Values:")
        print(f"  • Input Register 0-1: Pattern-based values (updated every {self.update_rate_ms}ms)")
        print(f"  • Holding Registers 0-1: Same as Input Registers")
        print("  • Coil 0: Toggle every update")
        print("-" * 70)
        print("Pattern Examples (with 60s period):")
        if self.pattern == 'sine':
            print("  • Sine wave: 400-600, cycles every 60 seconds")
        elif self.pattern == 'pulse':
            print("  • Pulse: 1000 for 30s, 100 for 30s")
        elif self.pattern == 'increment':
            print("  • Increment: 0 → 10000 in 60 seconds, then reset")
        elif self.pattern == 'decrement':
            print("  • Decrement: 10000 → 0 in 60 seconds, then reset")
        elif self.pattern == 'triangle':
            print("  • Triangle: 0 → 1000 → 0 in 60 seconds")
        elif self.pattern == 'sawtooth':
            print("  • Sawtooth: 0 → 1000 in 60 seconds, then reset")
        elif self.pattern == 'random':
            print("  • Random: changes every update, repeats every 60 seconds")
        elif self.pattern == 'constant':
            print("  • Constant: fixed values (no change)")
        print("-" * 70)
        print("Initial Values (per device):")
        print("  • Coils 0-4: ON")
        print("  • Holding Registers 0-4: [100+ID, 200+ID, 300+ID, 400+ID, 500+ID]")
        print("  • Input Registers 0-4: [25+ID, 26+ID, 27+ID, 28+ID, 29+ID]")
        print("  • Discrete Inputs 0-4: [1, 0, 1, 0, 1]")
        print("-" * 70)
        print("Available Address Spaces (0-based):")
        print("  • Coils (FC01, FC05, FC15): 0-99")
        print("  • Discrete Inputs (FC02): 0-99")
        print("  • Holding Registers (FC03, FC06, FC16): 0-99")
        print("  • Input Registers (FC04): 0-99")
        print("=" * 70)
        print("\nStarting server... Press Ctrl+C to stop\n")
        
        # เริ่มการอัปเดตค่าอัตโนมัติ
        self.update_register_demo()
        
        # เริ่ม server (serial)
        StartSerialServer(
            context=self.context,
            identity=identity,
            port=self.port,
            baudrate=baudrate,
            bytesize=8,
            parity='N',
            stopbits=1,
            timeout=max(0.1, self.update_rate_ms / 1000)  # timeout อย่างน้อย 100ms
        )

    def start_tcp(self, host='127.0.0.1', port=5020):
        """Start a Modbus TCP server for local testing."""
        if StartTcpServer is None:
            raise RuntimeError("StartTcpServer not available in pymodbus installation")

        identity = self.setup_device_info()
        
        print(f"Starting Modbus TCP Simulator on {host}:{port}")
        print(f"Update Rate: {self.update_rate_ms}ms ({1000/self.update_rate_ms:.1f} Hz)")
        print(f"Pattern: {self.pattern}")
        if self.pattern_period_sec > 0:
            print(f"Pattern Period: {self.pattern_period_sec} seconds per cycle")
        print("-" * 60)
        
        # start updater once
        self.update_register_demo()

        # Start TCP server (will block)
        StartTcpServer(
            context=self.context,
            identity=identity,
            address=(host, port)
        )

    def start_both(self, tcp_host='127.0.0.1', tcp_port=5020, baudrate=9600):
        """Start both Serial and TCP servers concurrently for testing.

        Runs both servers in background threads and keeps the main thread alive
        so Ctrl+C can stop the process.
        """
        identity = self.setup_device_info()

        print(f"Starting both Serial ({self.port}) and TCP ({tcp_host}:{tcp_port}) servers")
        print(f"Serial Baudrate: {baudrate}")
        print(f"Update Rate: {self.update_rate_ms}ms ({1000/self.update_rate_ms:.1f} Hz)")
        print(f"Pattern: {self.pattern}")
        if self.pattern_period_sec > 0:
            print(f"Pattern Period: {self.pattern_period_sec} seconds per cycle")
        print("-" * 60)

        # ensure updater runs once
        self.update_register_demo()

        # Serial server thread
        def run_serial():
            StartSerialServer(
                context=self.context,
                identity=identity,
                port=self.port,
                baudrate=baudrate,
                bytesize=8,
                parity='N',
                stopbits=1,
                timeout=max(0.1, self.update_rate_ms / 1000)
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
    parser = argparse.ArgumentParser(description='Modbus RTU/TCP Simulator with Pattern Period Control')
    parser.add_argument('--mode', choices=['serial', 'tcp', 'both'], default='serial', help='server mode')
    parser.add_argument('--serial-port', default='/tmp/vmodem1', help='serial device path')
    parser.add_argument('--baudrate', type=int, default=9600, help='serial baudrate (default: 9600)')
    parser.add_argument('--tcp-host', default='127.0.0.1', help='TCP host to bind')
    parser.add_argument('--tcp-port', type=int, default=5020, help='TCP port to bind')
    parser.add_argument('--slave-id', type=int, default=1, help='Starting slave id (default: 1)')
    parser.add_argument('--num-devices', type=int, default=1, help='Number of devices to simulate (default: 1)')
    parser.add_argument('--pattern', choices=ModbusRTUSimulator.PATTERNS, default='sine', 
                        help=f'Pattern for input registers: {", ".join(ModbusRTUSimulator.PATTERNS)} (default: sine)')
    parser.add_argument('--update-rate', type=int, default=100, 
                        help='Update rate in milliseconds (default: 100)')
    parser.add_argument('--pattern-period', type=float, default=60.0,
                        help='Pattern period in seconds for one complete cycle (default: 60.0). Use 0 for continuous/no cycle')

    args = parser.parse_args()

    # แสดง warning ถ้า update rate เร็วเกินไปสำหรับ baudrate 9600
    if args.baudrate <= 9600 and args.update_rate < 100:
        print(f"⚠️  Warning: Update rate {args.update_rate}ms at {args.baudrate} baudrate may cause communication issues")
        print(f"   Recommended: increase baudrate or set --update-rate >= 200\n")
    
    # แสดงข้อมูล pattern period
    if args.pattern_period > 0:
        print(f"📊 Pattern will complete 1 cycle every {args.pattern_period} seconds")
        if args.pattern in ['sine', 'triangle']:
            print(f"   Frequency: {1.0/args.pattern_period:.4f} Hz")
    else:
        print(f"📊 Pattern running continuously (no fixed cycle)")
    
    print()
    
    if args.mode == 'serial':
        simulator = ModbusRTUSimulator(
            port=args.serial_port, 
            slave_id=args.slave_id, 
            num_devices=args.num_devices, 
            pattern=args.pattern,
            update_rate_ms=args.update_rate,
            pattern_period_sec=args.pattern_period
        )
        try:
            simulator.start(baudrate=args.baudrate)
        except KeyboardInterrupt:
            print("\n\nSimulator stopped by user")
            simulator._running = False
        except Exception as e:
            print(f"\nError: {e}")
    elif args.mode == 'tcp':
        simulator = ModbusRTUSimulator(
            port=f"{args.tcp_host}:{args.tcp_port}", 
            slave_id=args.slave_id, 
            num_devices=args.num_devices, 
            pattern=args.pattern,
            update_rate_ms=args.update_rate,
            pattern_period_sec=args.pattern_period
        )
        try:
            simulator.start_tcp(host=args.tcp_host, port=args.tcp_port)
        except KeyboardInterrupt:
            print("\n\nTCP Simulator stopped by user")
            simulator._running = False
        except Exception as e:
            print(f"\nError: {e}")
    else:  # both
        simulator = ModbusRTUSimulator(
            port=args.serial_port, 
            slave_id=args.slave_id, 
            num_devices=args.num_devices, 
            pattern=args.pattern,
            update_rate_ms=args.update_rate,
            pattern_period_sec=args.pattern_period
        )
        try:
            simulator.start_both(
                tcp_host=args.tcp_host, 
                tcp_port=args.tcp_port,
                baudrate=args.baudrate
            )
        except KeyboardInterrupt:
            print("\n\nBoth servers stopped by user")
            simulator._running = False
        except Exception as e:
            print(f"\nError: {e}")