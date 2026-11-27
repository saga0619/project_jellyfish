import threading
import time
import serial
import logging


def calculate_crc(data):
    """Calculate CRC-8 for data"""
    crc = 0
    for byte in data[:-1]:  # Exclude the last byte (CRC byte)
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = (crc << 1) ^ 0x07  # Polynomial 0x07 for CRC-8
            else:
                crc <<= 1
            crc &= 0xFF  # Ensure CRC remains within 8 bits
    return crc


class ArduinoWorker(threading.Thread):
    def __init__(self, port="/dev/ttyACM1", baudrate=115200, tick=0.01):
        super().__init__(daemon=True)
        self.port = port
        self.baudrate = baudrate
        self.tick = tick
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        
        # Communication parameters
        self.signal = 1
        self.brightness_values = [0xFF, 0xFF, 0xFF, 0xFF]
        self.prism_led_value = [0xFF]
        self.prism_value = [64]
        
        # Auto signal toggle parameters
        self.auto_toggle_enabled = False
        self.motor_run_status = False
        self.signal_toggle_state = 0
        self.last_toggle_time = 0
        self.toggle_interval = 0.5  # seconds
        
        # Status data
        self.status = {
            'connected': False,
            'digital_output': 0,
            'received_brightness': [0] * 6,
            'switch_states': 0,
            'last_update': 0,
            'error_count': 0
        }
        
        # Serial connection
        self.ser = None
        self.t0 = 0
        
    def connect(self):
        """Connect to Arduino"""
        try:
            self.ser = serial.Serial(self.port, baudrate=self.baudrate, timeout=1)
            with self.lock:
                self.status['connected'] = True
            
            logging.info(f"Arduino Serial connected to {self.port}")
            return True
        except Exception as e:
            logging.error(f"Failed to connect to Arduino Serial: {e}")
            with self.lock:
                self.status['connected'] = False
            return False
    
    def disconnect(self):
        """Disconnect from Arduino"""
        if self.ser and self.ser.is_open:
            self.ser.close()
        with self.lock:
            self.status['connected'] = False
        logging.info("Arduino Serial disconnected")

    def set_prism_motor_value(self, value):
        """Set prism motor value (0-255)"""
        with self.lock:
            if 0 <= value <= 255:
                self.prism_value = [value]

    def set_brightness_values(self, values):
        """Set brightness values (4 bytes)"""
        if len(values) == 4:
            with self.lock:
                self.brightness_values = values.copy()
        else:
            logging.error("set brightness value length error")
    
    def set_led_brightness(self, led_index, brightness):
        """Set specific LED brightness (led_index: 0-4, brightness: 0-255)"""
        if 0 <= led_index <= 3 and 0 <= brightness <= 255:
            with self.lock:
                self.brightness_values[led_index] = brightness
        elif led_index == 4 and 0 <= brightness <= 255:
            with self.lock:
                self.prism_led_value = [brightness]

    def set_all_leds(self, brightness):
        """Set all LEDs to same brightness (brightness: 0-255)"""
        if 0 <= brightness <= 255:
            with self.lock:
                self.brightness_values = [brightness] * 4

    def set_prism_leds(self, value):
        """Set prism LED value (0-255)"""
        if 0 <= value <= 255:
            with self.lock:
                self.prism_led_value = [value]
    
    def set_signal(self, signal):
        """Set signal value (0 or 1)"""
        with self.lock:
            self.signal = signal
    
    def enable_auto_toggle(self, enabled=True):
        """Enable/disable automatic signal toggle"""
        with self.lock:
            self.auto_toggle_enabled = enabled
            self.last_toggle_time = time.time()
            self.signal_toggle_state = 0
        if enabled:
            logging.info("Arduino auto signal toggle enabled")
        else:
            logging.info("Arduino auto signal toggle disabled")
    
    def update_motor_run_status(self, is_running):
        """Update motor run status for signal control"""
        with self.lock:
            self.motor_run_status = is_running
    
    def get_status(self):
        """Get current status"""
        with self.lock:
            return self.status.copy()
    
    def stop(self):
        """Stop the worker thread"""
        self.stop_evt.set()
    
    def run(self):
        """Main thread loop"""
        self.t0 = time.time()
        
        while not self.stop_evt.is_set():
            if not self.status['connected']:
                time.sleep(self.tick)
                continue
            
            # Auto signal toggle logic
            current_time = time.time()
            if self.auto_toggle_enabled:
                if current_time - self.last_toggle_time >= self.toggle_interval:
                    with self.lock:
                        if self.motor_run_status:
                            # Motor running -> signal = 1 (fixed)
                            self.signal = 1
                        else:
                            # Motor not running -> toggle signal
                            self.signal_toggle_state = 1 - self.signal_toggle_state
                            self.signal = self.signal_toggle_state
                            logging.debug(f"Arduino signal auto-toggled to: {self.signal}")
                        self.last_toggle_time = current_time
                
            try:
                # Construct the data packet
                with self.lock:
                    signal = self.signal
                    send_data = self.brightness_values.copy() + self.prism_led_value + self.prism_value
                
                data = bytearray([signal]) + bytearray(send_data) + bytearray([0])
                crc = calculate_crc(data)
                data[7] = crc
                
                # Send data
                if self.ser and self.ser.is_open:
                    self.ser.write(data)
                    logging.debug(f"Data sent to {self.port}: {list(data)}")
                    
                    # Read response
                    response = self.ser.read(8)  # Expecting 8 bytes
                    # print(f"Response received from {self.port}: {list(response)}")
                    
                    if len(response) == 8:
                        received_crc = response[-1]
                        calculated_crc = calculate_crc(response)
                        
                        if received_crc == calculated_crc:
                            # Parse response
                            digital_output = response[0]
                            brightness_values = list(response[1:7])  # 6 bytes
                            switch_states = response[6]
                            
                            # Update status
                            with self.lock:
                                self.status.update({
                                    'digital_output': digital_output,
                                    'received_brightness': brightness_values,
                                    'switch_states': switch_states,
                                    'last_update': time.time(),
                                    'connected': True
                                })
                            
                            logging.debug(f"Digital Output: {digital_output}")
                            logging.debug(f"Brightness Values: {brightness_values}")
                            logging.debug(f"Switch States: {bin(switch_states)}")
                        else:
                            logging.warning("CRC mismatch in response")
                            with self.lock:
                                self.status['error_count'] += 1
                    else:
                        logging.warning(f"Invalid response length: {len(response)}")
                        with self.lock:
                            self.status['error_count'] += 1
                            
            except Exception as e:
                logging.error(f"Arduino Serial communication error: {e}")
                with self.lock:
                    self.status['error_count'] += 1
                    self.status['connected'] = False
                
                # Try to reconnect
                self.disconnect()
                time.sleep(1)  # Wait before retry
                self.connect()
            
            time.sleep(self.tick)
        
        # Cleanup on exit
        self.disconnect()
