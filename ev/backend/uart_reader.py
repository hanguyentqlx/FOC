# -*- coding: utf-8 -*-
# backend/uart_reader.py ?" High-Speed Datalogging (HSD) Binary packet parser
import threading
import time
import struct
import serial
import math
import numpy as np

THROTTLE_ADC_MIN = 400
THROTTLE_ADC_MAX = 3800
THROTTLE_ADC_RANGE = THROTTLE_ADC_MAX - THROTTLE_ADC_MIN

# Define the exact binary structure of the STM32 telemetry packet
PACKET_SIZE = 30
PACKET_DTYPE = np.dtype([
    ('header', '>u2'),
    ('rpm', '>i2'),
    ('thr', '>i2'),
    ('vq', '>i2'),
    ('state', 'u1'),
    ('angle', '>u2'),
    ('pa', '>i2'),
    ('pb', '>i2'),
    ('pc', '>i2'),
    ('ia', '>i2'),
    ('ib', '>i2'),
    ('ic', '>i2'),
    ('vbus', '>u2'),
    ('vsinh', '>u2'),
    ('offset', '>u2'),
    ('checksum', 'u1')
])

class STM32UARTReader:
    def __init__(self, port='/dev/ttyAMA0', baud=2000000, callback=None, raw_tx_callback=None, raw_rx_callback=None):
        self.port = port
        self.baud = baud
        self.callback = callback
        self.raw_tx_callback = raw_tx_callback
        self.raw_rx_callback = raw_rx_callback
        self.running = False
        self.ser = None
        self.error_count = 0
        self.byte_count = 0
        self.max_read_bytes = PACKET_SIZE * 500 # Read up to 500 packets per iteration

    def start(self):
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self):
        self.running = False
        if self.ser:
            try: self.ser.close()
            except: pass

    def _parse_chunk_vectorized(self, buf):
        '''
        Fast vectorized parsing using Numpy.
        Returns: (valid_arr, remaining_buf, dropped_count)
        '''
        idx = buf.find(b'\xAA\x55')
        if idx < 0:
            # No header found, keep last byte in case it's 0xAA
            return np.array([], dtype=PACKET_DTYPE), buf[-1:], 0
            
        buf = buf[idx:]
        num_complete = len(buf) // PACKET_SIZE
        if num_complete == 0:
            return np.array([], dtype=PACKET_DTYPE), buf, 0
            
        valid_len = num_complete * PACKET_SIZE
        data_to_parse = buf[:valid_len]
        remaining_buf = buf[valid_len:]
        
        # 1. Cast directly to structured array
        arr = np.frombuffer(data_to_parse, dtype=PACKET_DTYPE)
        
        # 2. Vectorized Checksum Calculation (XOR of bytes 2 to 27)
        raw_bytes = np.frombuffer(data_to_parse, dtype=np.uint8).reshape(num_complete, PACKET_SIZE)
        payload = raw_bytes[:, 2:29]
        calc_chk = np.bitwise_xor.reduce(payload, axis=1)
        
        # 3. Validate
        valid_mask = (calc_chk == arr['checksum']) & (arr['header'] == 0xAA55)
        
        if not np.all(valid_mask):
            # Alignment lost or corruption. Keep valid packets before the first invalid one.
            first_invalid = np.argmax(~valid_mask)
            valid_arr = arr[:first_invalid]
            # Discard the invalid packet header by skipping 1 byte, so the next loop finds the true 0xAA 0x55
            remaining_buf = buf[first_invalid * PACKET_SIZE + 1:]
            dropped = num_complete - first_invalid
            return valid_arr, remaining_buf, dropped
            
        return arr[valid_mask], remaining_buf, 0

    def _loop(self):
        buf = bytearray()
        
        while self.running:
            try:
                if self.ser is None or not self.ser.is_open:
                    try:
                        self.ser = serial.Serial(
                            self.port,
                            self.baud,
                            timeout=0,
                            write_timeout=0
                        )
                        self.ser.reset_input_buffer()
                        print(f"UART OK: {self.port} @ {self.baud}")
                    except Exception as e:
                        print(f"UART Open Error on {self.port}: {e}")
                        time.sleep(1)
                        continue

                # Low-latency read
                available = self.ser.in_waiting
                if available <= 0:
                    time.sleep(0.0005)
                    continue

                # Protect against OS buffer overflow by discarding oldest data if severely lagging
                if available > self.max_read_bytes * 5:
                    drop_len = available - self.max_read_bytes
                    if drop_len > 0:
                        self.ser.read(drop_len)
                        available -= drop_len
                        self.error_count += drop_len // PACKET_SIZE

                to_read = min(available, self.max_read_bytes)
                chunk = self.ser.read(to_read)
                if not chunk:
                    continue
                    
                buf.extend(chunk)

                if len(buf) < PACKET_SIZE:
                    continue
                    
                # HSD Vectorized Parsing
                valid_arr, buf, dropped = self._parse_chunk_vectorized(buf)
                self.error_count += dropped
                
                if len(valid_arr) > 0:
                    if self.raw_rx_callback:
                        # Send 1 sample for debug visualization
                        now = time.time()
                        if not hasattr(self, '_last_rx_cb_time'):
                            self._last_rx_cb_time = 0
                        if now - self._last_rx_cb_time > 0.1:
                            # Re-pack the first packet for raw rx
                            pkt_bytes = valid_arr[0].tobytes()
                            self.raw_rx_callback(pkt_bytes)
                            self._last_rx_cb_time = now

                    if self.callback:
                        # Dispatch Numpy array directly to UI thread queue
                        self.callback(valid_arr)

            except Exception as e:
                print(f"UART err: {e}")
                time.sleep(0.5)

    def write_command(self, cmd, val):
        if self.ser and self.ser.is_open:
            try:
                pkt = bytes([0xAA, 0x55, int(cmd), int(val)])
                if self.raw_tx_callback:
                    self.raw_tx_callback(pkt)
                self.ser.write(pkt)
                self.ser.flush()
                # Delay to prevent STM32 UART hardware FIFO (8 bytes) overrun
                time.sleep(0.002) 
            except Exception as e:
                print(f"UART TX Error: {e}")
