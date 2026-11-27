#!/usr/bin/env python3
"""
Jellyfish Headless Mode
Arduino bit 2 트리거로 Motor(홈잉+Wave) + Train(Profile) 동시 실행
"""
import sys
import time
import logging
import signal
import yaml
from src.motor_worker import MotorWorker
from src.train_worker import TrainWorker
from src.arduino_worker import ArduinoWorker

running = True

def signal_handler(sig, frame):
    global running
    print("\n\nShutdown signal received...")
    running = False

def load_config(config_path='config.yaml'):
    try:
        with open(config_path) as f:
            return yaml.safe_load(f)
    except Exception as e:
        logging.error(f"Failed to load config: {e}")
        sys.exit(1)

def setup_logging():
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s - %(levelname)s - %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S'
    )

def wait_for_trigger(arduino, bit=2):
    """Arduino bit가 1이 될 때까지 대기"""
    logging.info(f"Waiting for Arduino trigger (bit {bit})...")
    while running:
        status = arduino.get_status()
        if status and 'switch_states' in status:
            if ((status['switch_states'] >> bit) & 0x01) == 1:
                logging.info(f"Trigger detected!")
                return True
        time.sleep(0.1)
    return False

def wait_for_homing(motor, timeout=30.0):
    """홈잉 완료 대기"""
    logging.info("Waiting for homing...")
    start = time.time()
    while time.time() - start < timeout:
        status = motor.get_status()
        if not status.get('homing', False):
            logging.info("Homing completed")
            return True
        time.sleep(0.1)
    return False

def main():
    global running
    setup_logging()
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    logging.info("=" * 60)
    logging.info("Jellyfish Headless Mode")
    logging.info("=" * 60)
    
    config = load_config()
    
    # Workers
    motor = None
    train = None
    arduino = None
    
    try:
        # Arduino 연결
        logging.info("Connecting to Arduino...")
        arduino_cfg = config.get('arduino', {})
        arduino = ArduinoWorker(
            port=arduino_cfg.get('port', '/dev/ttyARDUINO'),
            baudrate=arduino_cfg.get('baudrate', 115200),
            tick=arduino_cfg.get('tick', 0.01)
        )
        if not arduino.connect():
            logging.error("Arduino connection failed")
            sys.exit(1)
        arduino.start()
        logging.info("Arduino connected")
        time.sleep(1.0)
        
        # Arduino 트리거 대기
        if not wait_for_trigger(arduino, bit=2):
            sys.exit(1)
        
        logging.info("-" * 60)
        logging.info("Trigger received - Starting sequence")
        logging.info("-" * 60)
        
        # Motor 연결
        logging.info("Connecting to motor...")
        motor_cfg = config.get('motor', {})
        motor = MotorWorker(
            port=motor_cfg['port'],
            baudrate=motor_cfg['baudrate'],
            tick=motor_cfg.get('tick', 0.016),
            recording=config.get('recording')
        )
        motor.start()
        logging.info("Motor connected")
        time.sleep(1.0)
        
        # Train 연결
        logging.info("Connecting to train...")
        train_cfg = config.get('train', {})
        train = TrainWorker(
            channel=train_cfg['channel'],
            motor_id=train_cfg['motor_id'],
            tick=train_cfg.get('tick', 0.0025),
            train_config=train_cfg,
            recording=config.get('recording')
        )
        train.start()
        logging.info("Train connected")
        time.sleep(1.0)
        
        # MOTOR: 홈잉
        logging.info("-" * 60)
        logging.info("MOTOR: Homing")
        logging.info("-" * 60)
        motor.send_command({'type': 'homing'})
        
        if not wait_for_homing(motor, timeout=30.0):
            logging.error("Homing timeout")
            sys.exit(1)
        time.sleep(1.0)
        
        # MOTOR: Wave motion 시작
        logging.info("-" * 60)
        logging.info("MOTOR: Starting wave motion")
        wave_cfg = motor_cfg.get('wave', {})
        logging.info(f"Amplitude={wave_cfg.get('amplitude', 7.5)}°, "
                    f"Frequency={wave_cfg.get('frequency', 0.5)}Hz")
        logging.info("-" * 60)
        
        motor.send_command({
            'type': 'wave_start',
            'amplitude': wave_cfg.get('amplitude', 7.5),
            'frequency': wave_cfg.get('frequency', 0.5),
            'vel': wave_cfg.get('velocity', 60),
            'acc': wave_cfg.get('acceleration', 10000),
            'start_angle': wave_cfg.get('start_angle'),
            'approach_vel': wave_cfg.get('approach_velocity')
        })
        
        # TRAIN: Velocity profile 시작
        logging.info("-" * 60)
        logging.info("TRAIN: Starting velocity profile")
        profile_cfg = train_cfg.get('profile', {})
        logging.info(f"Target V={profile_cfg.get('velocity', 4000)} ERPM, "
                    f"A Target V={profile_cfg.get('a_velocity', 2000)} ERPM")
        logging.info(f"Accel={profile_cfg.get('acceleration', 10000)} ERPM/s, "
                    f"Hold={profile_cfg.get('hold_time', 10.0)}s, "
                    f"A Hold={profile_cfg.get('a_hold_time', 2.0)}s")
        logging.info("-" * 60)
        
        train.send_command({
            'type': 'start_profile',
            'velocity': profile_cfg.get('velocity', 4000),
            'a_velocity': profile_cfg.get('a_velocity', 2000),
            'accel': profile_cfg.get('acceleration', 10000),
            'hold_time': profile_cfg.get('hold_time', 10.0),
            'a_hold_time': profile_cfg.get('a_hold_time', 2.0),
            'stop_time': profile_cfg.get('stop_time', 1.0),
            'direction': profile_cfg.get('direction', 1)
        })
        
        logging.info("=" * 60)
        logging.info("Both Motor and Train running. Press Ctrl+C to stop")
        logging.info("=" * 60)
        
        # Main loop
        last_print = time.time()
        while running:
            # Arduino switch → Train에 전달
            if arduino:
                arduino_st = arduino.get_status()
                if arduino_st and 'switch_states' in arduino_st:
                    train.send_command({
                        'type': 'update_switch_status',
                        'switch_status': arduino_st['switch_states']
                    })
            
            # 주기적 상태 출력 (5초마다)
            if time.time() - last_print >= 5.0:
                motor_st = motor.get_status()
                train_st = train.get_status()
                
                logging.info("-" * 60)
                logging.info(f"MOTOR: Pos={motor_st.get('qdeg', 0):+7.3f}°")
                logging.info(f"TRAIN: Phase={train_st.get('phase', 'N/A')}, "
                           f"Vel={train_st.get('velocity', 0):+8.0f} ERPM")
                logging.info("-" * 60)
                last_print = time.time()
            
            time.sleep(0.1)
        
        # Cleanup
        logging.info("\nStopping...")
        motor.send_command({'type': 'wave_stop'})
        train.send_command({'type': 'stop_profile'})
        time.sleep(0.5)
        
    except Exception as e:
        logging.error(f"Error: {e}", exc_info=True)
    finally:
        if motor:
            motor.stop()
        if train:
            train.stop()
        if arduino:
            arduino.stop()
        logging.info("Terminated")
        logging.info("=" * 60)

if __name__ == "__main__":
    main()
