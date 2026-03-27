#!/usr/bin/env python3
“””
PIR Sensor Monitor Node (ROS2 Python)
SeamlessTrack-PX4.2 / px_pir package

Reads JSON events from pir_sensor_px.ino and prints to stdout,
matching the output format of pir_sensor_validate.py.

Usage:
ros2 run px_pir pir_monitor
ros2 run px_pir pir_monitor –ros-args -p port:=/dev/ttyUSB1
“””

import json
import threading
import time
from datetime import datetime

import rclpy
from rclpy.node import Node

import serial
from serial.tools import list_ports

class PIRMonitorNode(Node):
“””
Standalone PIR monitor node.
No inter-node communication — stdout output only.
Intended for hardware validation in the ROS2 environment.
“””

```
def __init__(self):
    super().__init__('pir_monitor')

    # --- Parameters ---
    self.declare_parameter('port', '')          # empty = auto-detect
    self.declare_parameter('baudrate', 115200)

    port_param = self.get_parameter('port').value
    baudrate   = self.get_parameter('baudrate').value

    # --- Statistics (mirrors pir_sensor_validate.py) ---
    self.detection_count    = 0
    self.total_duration_ms  = 0
    self.start_time         = datetime.now()

    # --- Serial connection ---
    port = port_param if port_param else self._auto_detect_port()
    if port is None:
        self.get_logger().error('No serial port available. Shutting down.')
        raise SystemExit(1)

    self.get_logger().info(f'Connecting to {port} @ {baudrate} baud...')
    try:
        self._ser = serial.Serial(port, baudrate, timeout=1)
        time.sleep(2)   # wait for Arduino reset
        self.get_logger().info('Connected.\n')
    except serial.SerialException as e:
        self.get_logger().error(f'Serial error: {e}')
        raise SystemExit(1)

    # --- Reader thread ---
    self._running = True
    self._thread  = threading.Thread(target=self._read_loop, daemon=True)
    self._thread.start()

# ------------------------------------------------------------------
# Serial auto-detect (same logic as pir_sensor_validate.py)
# ------------------------------------------------------------------
def _auto_detect_port(self):
    ports = list(list_ports.comports())
    if not ports:
        self.get_logger().error('No serial ports found.')
        return None

    self.get_logger().info('Available ports:')
    for i, p in enumerate(ports):
        self.get_logger().info(f'  [{i}] {p.device}  {p.description}')

    for p in ports:
        if 'arduino' in p.description.lower() or 'ch340' in p.description.lower():
            self.get_logger().info(f'Auto-selected: {p.device}')
            return p.device

    # fallback: first port
    self.get_logger().warn(f'Could not auto-detect Arduino. Using {ports[0].device}')
    return ports[0].device

# ------------------------------------------------------------------
# Serial read loop (runs in background thread)
# ------------------------------------------------------------------
def _read_loop(self):
    print('=' * 60)
    print('PIR Sensor Monitor (ROS2) - Press Ctrl+C to stop')
    print('=' * 60)
    print('Waiting for sensor events...\n')

    while self._running and rclpy.ok():
        try:
            raw = self._ser.readline()
            if not raw:
                continue
            line = raw.decode(errors='replace').strip()
            if not line:
                continue

            now = datetime.now().strftime('%H:%M:%S.%f')[:-3]

            try:
                data = json.loads(line)
                self._process_event(data, now)
            except json.JSONDecodeError:
                print(f'[{now}] RAW: {line}')

        except serial.SerialException as e:
            self.get_logger().error(f'Serial read error: {e}')
            break
        except Exception as e:
            self.get_logger().error(f'Unexpected error: {e}')
            break

# ------------------------------------------------------------------
# Event processing (identical semantics to pir_sensor_validate.py)
# ------------------------------------------------------------------
def _process_event(self, data: dict, timestamp: str):
    event      = data.get('event', '?')
    state      = data.get('state', 0)
    duration   = data.get('dur', 0)
    sensor_ts  = data.get('ts', 0)
    sensor_id  = data.get('sensor_id', '-')

    if event == 'init':
        print(f'[{timestamp}] ✓ Sensor initialized '
              f'(id={sensor_id}, Arduino ts: {sensor_ts}ms)')

    elif event == 'detect_start':
        self.detection_count += 1
        print(f'[{timestamp}] 🔴 DETECTED  (#{self.detection_count}, id={sensor_id})')

    elif event == 'detect_end':
        self.total_duration_ms += duration
        dur_sec = duration / 1000.0
        print(f'[{timestamp}] ⚪ CLEARED   '
              f'(duration: {dur_sec:.2f}s, id={sensor_id})')

    elif event == 'heartbeat':
        state_str = 'ACTIVE' if state else 'idle'
        print(f'[{timestamp}] ♥  heartbeat '
              f'({state_str}, dur: {duration}ms, id={sensor_id})')

# ------------------------------------------------------------------
# Summary (called on shutdown)
# ------------------------------------------------------------------
def _print_summary(self):
    elapsed = (datetime.now() - self.start_time).total_seconds()
    avg_dur = (
        self.total_duration_ms / self.detection_count / 1000.0
        if self.detection_count else 0
    )
    print('\n' + '=' * 60)
    print('VALIDATION SUMMARY')
    print('=' * 60)
    print(f'  Total runtime:      {elapsed:.1f} seconds')
    print(f'  Detection count:    {self.detection_count}')
    print(f'  Average duration:   {avg_dur:.2f} seconds')
    print(f'  Total detect time:  {self.total_duration_ms / 1000.0:.2f} seconds')
    print('=' * 60)
    if self.detection_count > 0:
        print('\n✓ Sensor is working correctly!')
    else:
        print('\n⚠ No detections recorded. Check wiring and warm-up (~30s).')

# ------------------------------------------------------------------
# Cleanup
# ------------------------------------------------------------------
def destroy_node(self):
    self._running = False
    self._print_summary()
    if hasattr(self, '_ser') and self._ser.is_open:
        self._ser.close()
    super().destroy_node()
```

# –––––––––––––––––––––––––––––––––––

# Entry point

# –––––––––––––––––––––––––––––––––––

def main(args=None):
rclpy.init(args=args)
try:
node = PIRMonitorNode()
rclpy.spin(node)
except KeyboardInterrupt:
pass
except SystemExit:
pass
finally:
if rclpy.ok():
rclpy.shutdown()

if **name** == ‘**main**’:
main()
