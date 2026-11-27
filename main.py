#!/usr/bin/env python3
"""
Project Jellyfish - GUI Mode
Main GUI application using separated controller architecture
"""
import sys
import time
import logging
import pathlib
import yaml
import argparse
import os
import threading
from PyQt5 import QtWidgets, uic
from PyQt5.QtCore import QTimer

# Import workers
from src.motor_worker import MotorWorker
from src.train_worker import TrainWorker
from src.arduino_worker import ArduinoWorker
from drivers.motor_driver import CNT2DEG


def resource_path(relative: str) -> pathlib.Path:
    """리소스 파일 경로 반환"""
    base = pathlib.Path(__file__).parent
    return base / relative


def load_config(config_path='config.yaml'):
    """Load configuration from YAML file"""
    try:
        with open(config_path, 'r') as f:
            config = yaml.safe_load(f)
        return config
    except Exception as e:
        logging.error(f"Failed to load config: {e}")
        # Return default config
        return {
            'motor': {'port': '/dev/ttyMOTOR', 'baudrate': 38400},
            'train': {'channel': 'can0', 'motor_id': 104},
            'arduino': {'port': '/dev/ttyARDUINO', 'baudrate': 115200}
        }


def stop_worker(worker):
    """재연결 전에 이전 워커(프로세스/스레드)를 정리. None이면 무시"""
    if worker is None:
        return
    try:
        worker.stop()
    except Exception as e:
        logging.warning(f"Failed to stop previous worker: {e}")
    if isinstance(worker, threading.Thread):
        try:
            worker.join(timeout=1.0)
        except RuntimeError:
            pass  # 시작되지 않은 스레드
        try:
            worker.disconnect()
        except Exception:
            pass


def wait_status(worker, timeout=2.0):
    """워커의 첫 상태가 올 때까지 최대 timeout초 대기, 상태(dict) 반환 (없으면 {})"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        st = worker.get_status()
        if st:
            return st
        time.sleep(0.05)
    return {}


def save_wave_config(values, config_path='config.yaml'):
    """
    config.yaml의 motor.wave 블록에서 지정한 키의 값만 바꿔 저장 (주석/순서 유지)
    values: {'amplitude': 44.0, 'start_angle': None, ...}  None은 YAML null로 저장
    """
    def fmt(v):
        return 'null' if v is None else str(v)

    lines = open(config_path).read().split('\n')
    # motor: → (들여쓰기 2) wave: 블록 찾기
    i_motor = next(i for i, l in enumerate(lines) if l.rstrip() == 'motor:')
    i_wave = next(i for i in range(i_motor + 1, len(lines)) if lines[i].rstrip() == '  wave:')
    end = i_wave + 1
    while end < len(lines) and (lines[end].startswith('    ') or lines[end].strip() == ''):
        if lines[end].strip() == '' and not (end + 1 < len(lines) and lines[end + 1].startswith('    ')):
            break
        end += 1
    remaining = dict(values)
    for i in range(i_wave + 1, end):
        l = lines[i]
        key = l.strip().split(':', 1)[0]
        if l.startswith('    ') and not l.startswith('     ') and key in remaining:
            comment = ''
            if '#' in l:
                comment = '  #' + l.split('#', 1)[1]
            lines[i] = f"    {key}: {fmt(remaining.pop(key))}{comment}"
    # 없는 키는 블록 끝에 추가
    insert_at = end
    while insert_at > i_wave + 1 and lines[insert_at - 1].strip() == '':
        insert_at -= 1
    for k, v in remaining.items():
        lines.insert(insert_at, f"    {k}: {fmt(v)}")
        insert_at += 1
    tmp = config_path + '.tmp'
    with open(tmp, 'w') as f:
        f.write('\n'.join(lines))
    os.replace(tmp, config_path)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, auto_homing_enabled=True):
        super().__init__()
        
        # Auto homing flag
        self.auto_homing_enabled = auto_homing_enabled
        
        # .ui 파일 로드
        ui_path = resource_path("resources/mainwindow.ui")
        uic.loadUi(ui_path, self)
        
        # Load configuration
        self.config = load_config()
        
        # Initialize workers
        self.motor_worker = None
        self.train_worker = None
        self.motor_connected = False
        self.train_connected = False
        
        # Arduino 상태
        self.arduino_worker: ArduinoWorker | None = None
        self.arduino_connected = False
        
        # 반복 모드 상태
        self.repeat_running = False
        self.repeat_current_command = 'left'
        self.repeat_waiting_complete = False
        self.last_pr_status_code = 0
        
        # Wave motion 상태
        self.wave_running = False
        
        # 자동 시퀀스 상태
        self.auto_homing_triggered = False
        self.motor_homing_done = False
        self.train_homing_done = False
        self.last_bit2_state = 0
        self.last_motor_run_state = None  # Track motor RUN state changes
        
        # State machine states
        self.system_state = "WAITING_CONNECTION"  # WAITING_CONNECTION, CONNECTED_WAITING_RUN, HOMING, READY, RUNNING
        self.led_blink_state = 0
        self.last_blink_time = 0
        self.led_pattern_step = 0  # For multi-step LED patterns
        
        # 로깅 설정
        self.setup_logging()
        
        # 버튼 연결
        self.pushButton_homing.clicked.connect(self.on_homing_clicked)
        self.pushButton_send_left.clicked.connect(self.on_send_left_clicked)
        self.pushButton_send_right.clicked.connect(self.on_send_right_clicked)
        self.pushButton_repeat.clicked.connect(self.on_repeat_clicked)
        self.pushButton_wave.clicked.connect(self.on_wave_clicked)
        self.pushButton_wave_save.clicked.connect(self.on_wave_save_clicked)
        self.pushButton_train_homing.clicked.connect(self.on_train_homing_clicked)
        self.pushButton_train_profile.clicked.connect(self.on_train_profile_clicked)
        self.pushButton_train_wave.clicked.connect(self.on_train_wave_clicked)
        self.pushButton_estop.clicked.connect(self.on_estop_clicked)
        
        # 버튼 초기 상태 설정
        self.pushButton_homing.setEnabled(False)
        self.pushButton_send_left.setEnabled(False)
        self.pushButton_send_right.setEnabled(False)
        self.pushButton_repeat.setEnabled(False)
        self.pushButton_wave.setEnabled(False)
        self.pushButton_train_homing.setEnabled(False)
        self.pushButton_train_profile.setEnabled(False)
        self.pushButton_train_wave.setEnabled(False)
        self.pushButton_estop.setEnabled(False)
        
        # 60Hz 타이머 설정
        self.timer = QTimer(self)
        self.timer.setInterval(17)  # 1000ms / 60Hz ≈ 16.67ms
        self.timer.timeout.connect(self.on_tick)
        self.timer.start()
        
        # 자동 연결 및 재시도 타이머 설정 (5초마다)
        self.retry_timer = QTimer(self)
        self.retry_timer.setInterval(5000)  # 5000ms = 5 seconds
        self.retry_timer.timeout.connect(self.retry_connections)
        self.retry_timer.start()
        
        logging.info("Application started")
        
        # config 값을 UI에 로드
        self.load_config_to_ui()
        
        # 시작 시 자동으로 모든 장치 연결 시도
        self.auto_connect_all_devices()
    
    def setup_logging(self):
        """로깅 시스템 설정"""
        logging.basicConfig(
            level=logging.INFO,
            format='%(asctime)s - %(levelname)s - %(message)s',
            datefmt='%Y-%m-%d %H:%M:%S'
        )
    
    def load_config_to_ui(self):
        """config.yaml의 값을 UI 입력 필드에 로드"""
        try:
            # Motor config
            motor_cfg = self.config.get('motor', {})
            
            # Motor left command
            left_cfg = motor_cfg.get('left', {})
            self.lineEdit_target_left.setText(str(left_cfg.get('target', -7.5)))
            self.lineEdit_vel_left.setText(str(left_cfg.get('velocity', 60)))
            self.lineEdit_acc_left.setText(str(left_cfg.get('acceleration', 10000)))
            self.lineEdit_wait_left.setText(str(left_cfg.get('wait', 0)))
            
            # Motor right command
            right_cfg = motor_cfg.get('right', {})
            self.lineEdit_target_right.setText(str(right_cfg.get('target', 7.5)))
            self.lineEdit_vel_right.setText(str(right_cfg.get('velocity', 60)))
            self.lineEdit_acc_right.setText(str(right_cfg.get('acceleration', 10000)))
            self.lineEdit_wait_right.setText(str(right_cfg.get('wait', 0)))
            
            # Motor wave motion
            wave_cfg = motor_cfg.get('wave', {})
            self.lineEdit_wave_amplitude.setText(str(wave_cfg.get('amplitude', 7.5)))
            self.lineEdit_wave_frequency.setText(str(wave_cfg.get('frequency', 0.5)))
            self.lineEdit_wave_vel.setText(str(wave_cfg.get('velocity', 60)))
            self.lineEdit_wave_acc.setText(str(wave_cfg.get('acceleration', 10000)))
            start_angle = wave_cfg.get('start_angle')
            self.lineEdit_wave_start.setText('' if start_angle is None else str(start_angle))
            self.lineEdit_wave_approach_vel.setText(str(wave_cfg.get('approach_velocity', 30)))
            
            # Train config
            train_cfg = self.config.get('train', {})
            
            # Train velocity profile
            profile_cfg = train_cfg.get('profile', {})
            self.lineEdit_train_velocity.setText(str(profile_cfg.get('velocity', 4000)))
            self.lineEdit_train_a_velocity.setText(str(profile_cfg.get('a_velocity', 2000)))
            self.lineEdit_train_accel.setText(str(profile_cfg.get('acceleration', 10000)))
            self.lineEdit_train_hold.setText(str(profile_cfg.get('hold_time', 10.0)))
            self.lineEdit_train_a_hold.setText(str(profile_cfg.get('a_hold_time', 2.0)))
            
            # Train wave motion
            train_wave_cfg = train_cfg.get('wave', {})
            self.lineEdit_train_wave_amp.setText(str(train_wave_cfg.get('amplitude', 2000)))
            self.lineEdit_train_wave_freq.setText(str(train_wave_cfg.get('frequency', 0.0369)))
            
            logging.info("Config values loaded to UI")
            
        except Exception as e:
            logging.error(f"Failed to load config to UI: {e}")
    
    def auto_connect_all_devices(self):
        """시작 시 모든 장치에 자동 연결 시도"""
        logging.info("Attempting to auto-connect to all devices...")
        
        # Motor 연결 시도
        if not self.motor_connected:
            self.auto_connect_motor()
        
        # Train 연결 시도
        if not self.train_connected:
            self.auto_connect_train()
        
        # Arduino 연결 시도
        if not self.arduino_connected:
            self.auto_connect_arduino()
    
    def retry_connections(self):
        """연결 재시도 타이머 콜백 - 5초마다 실패한 연결 재시도"""
        # Motor 재연결 시도
        if not self.motor_connected:
            logging.info("Retrying motor connection...")
            self.auto_connect_motor()
        
        # Train 재연결 시도
        if not self.train_connected:
            logging.info("Retrying train connection...")
            self.auto_connect_train()
        
        # Arduino 재연결 시도
        if not self.arduino_connected:
            logging.info("Retrying Arduino connection...")
            self.auto_connect_arduino()
        
        # 자동 homing 시퀀스 (auto_homing_enabled=True일 때만)
        if self.auto_homing_enabled and not self.auto_homing_triggered and self.motor_connected and self.train_connected and self.arduino_connected:
            # Motor RUN 상태 확인
            motor_running = False
            if self.motor_worker:
                motor_st = self.motor_worker.get_status()
                motor_running = motor_st.get('run', False)
            
            if motor_running:
                self.auto_homing_triggered = True
                logging.info("AUTO HOMING: Motor RUN confirmed, starting homing sequence...")
                
                # Motor homing 시작
                if self.motor_worker:
                    self.motor_worker.send_command({'type': 'homing'})
                    logging.info("AUTO HOMING: Motor homing started")
                
                # Train homing 시작
                if self.train_worker:
                    train_config = self.config.get('train', {})
                    homing_config = train_config.get('homing', {})
                    fast_velocity = homing_config.get('fast_velocity', -1000)
                    slow_velocity = homing_config.get('slow_velocity', -100)
                    current_threshold = homing_config.get('current_threshold', 1.0)
                    
                    self.train_worker.send_command({
                        'type': 'start_homing',
                        'fast_velocity': fast_velocity,
                        'slow_velocity': slow_velocity,
                        'current_threshold': current_threshold
                    })
                    logging.info("AUTO HOMING: Train homing started")
    
    def auto_connect_motor(self):
        """Motor 자동 연결"""
        try:
            motor_config = self.config.get('motor', {})
            port = motor_config.get('port', '/dev/ttyMOTOR')
            baudrate = motor_config.get('baudrate', 38400)
            tick = motor_config.get('tick', 0.016)
            
            stop_worker(self.motor_worker)  # 이전 워커가 남아 있으면 먼저 정리
            self.motor_worker = MotorWorker(port, baudrate, tick, recording=self.config.get('recording'))
            self.motor_worker.start()
            
            # 연결 확인을 위해 잠시 대기 후 상태 체크
            wait_status(self.motor_worker, 2.0)  # 첫 상태 수신까지 최대 2초 대기 (고정 대기 시 중복 워커 생성 방지)
            status = self.motor_worker.get_status()
            
            if status and 'ready' in status:
                # 정상 연결
                self.motor_connected = True
                self.label_connect.setText("CONNECTED")
                self.label_connect.setStyleSheet("color: green; font-weight: bold;")
                self.pushButton_homing.setEnabled(True)
                self.pushButton_send_left.setEnabled(True)
                self.pushButton_send_right.setEnabled(True)
                self.pushButton_repeat.setEnabled(True)
                self.pushButton_wave.setEnabled(True)
                self.pushButton_estop.setEnabled(True)
                logging.info(f"Motor connected on {port}")
            else:
                # 연결 실패
                raise Exception("No status received from motor")
                
        except Exception as e:
            self.motor_connected = False
            self.label_connect.setText("DISCONNECTED")
            self.label_connect.setStyleSheet("color: red; font-weight: bold;")
            if self.motor_worker:
                try:
                    self.motor_worker.stop()
                except:
                    pass
                self.motor_worker = None
            logging.warning(f"Motor connection failed: {e}")
    
    def auto_connect_train(self):
        """Train 자동 연결"""
        try:
            train_config = self.config.get('train', {})
            channel = train_config.get('channel', 'can0')
            motor_id = train_config.get('motor_id', 104)
            tick = train_config.get('tick', 0.0025)
            
            stop_worker(self.train_worker)  # 이전 워커가 남아 있으면 먼저 정리
            self.train_worker = TrainWorker(channel, motor_id, tick, train_config=train_config, recording=self.config.get('recording'))
            self.train_worker.start()
            
            # Train은 CAN 메시지를 받으면 연결된 것으로 확인
            # 잠시 대기 후 상태 메시지 수신 확인
            wait_status(self.train_worker, 2.0)  # 첫 상태 수신까지 최대 2초 대기 (고정 대기 시 중복 워커 생성 방지)
            train_st = self.train_worker.get_status()
            
            if train_st and 'velocity' in train_st:
                # CAN 메시지를 받았으므로 연결 성공
                self.train_connected = True
                self.label_train_connect.setText("CONNECTED")
                self.label_train_connect.setStyleSheet("color: green; font-weight: bold;")
                self.pushButton_train_homing.setEnabled(True)
                self.pushButton_train_profile.setEnabled(True)
                self.pushButton_train_wave.setEnabled(True)
                logging.info(f"Train connected on {channel} (motor_id={motor_id})")
            else:
                # CAN 메시지를 받지 못함
                raise Exception("No CAN messages received from train motor")
                
        except Exception as e:
            self.train_connected = False
            self.label_train_connect.setText("DISCONNECTED")
            self.label_train_connect.setStyleSheet("color: red; font-weight: bold;")
            if self.train_worker:
                try:
                    self.train_worker.stop()
                except:
                    pass
                self.train_worker = None
            logging.warning(f"Train connection failed: {e}")
    
    def auto_connect_arduino(self):
        """Arduino 자동 연결"""
        try:
            arduino_config = self.config.get('arduino', {})
            port = arduino_config.get('port', '/dev/ttyARDUINO')
            baudrate = arduino_config.get('baudrate', 115200)
            tick = arduino_config.get('tick', 0.01)
            
            stop_worker(self.arduino_worker)  # 이전 워커가 남아 있으면 먼저 정리
            self.arduino_worker = ArduinoWorker(port=port, baudrate=baudrate, tick=tick)
            
            # 연결 시도
            if self.arduino_worker.connect():
                self.arduino_worker.start()
                
                # 연결 확인을 위해 잠시 대기 후 상태 체크
                time.sleep(0.1)
                status = self.arduino_worker.get_status()
                
                if status and status.get('connected', False):
                    # 정상 연결
                    self.arduino_connected = True
                    self.label_arduino_connect.setText("CONNECTED")
                    self.label_arduino_connect.setStyleSheet("color: green; font-weight: bold;")
                    logging.info(f"Arduino connected successfully on {port}")
                else:
                    raise Exception("Arduino connection status check failed")
            else:
                raise Exception("Failed to open Arduino port")
                
        except Exception as e:
            self.arduino_connected = False
            self.label_arduino_connect.setText("DISCONNECTED")
            self.label_arduino_connect.setStyleSheet("color: red; font-weight: bold;")
            if self.arduino_worker:
                try:
                    self.arduino_worker.stop()
                except:
                    pass
                self.arduino_worker = None
            logging.warning(f"Arduino connection failed: {e}")
    
    def on_homing_clicked(self):
        """Homing 버튼 핸들러"""
        if self.motor_connected and self.motor_worker:
            self.motor_worker.send_command({'type': 'homing'})
    
    def on_send_left_clicked(self):
        """Command A 단독 실행 버튼 핸들러"""
        try:
            target_deg = float(self.lineEdit_target_left.text())
            vel = int(self.lineEdit_vel_left.text())
            acc_dec = int(self.lineEdit_acc_left.text())
            wait = int(self.lineEdit_wait_left.text())
            
            self.motor_worker.send_command({
                'type': 'move',
                'target': target_deg,
                'vel': vel,
                'acc': acc_dec,
                'wait': wait
            })
            
        except ValueError:
            logging.error("Invalid input values for Command A")
            QtWidgets.QMessageBox.warning(self, "Input Error", 
                "Please enter valid numeric values for Command A parameters")
    
    def on_send_right_clicked(self):
        """Command B 단독 실행 버튼 핸들러"""
        try:
            target_deg = float(self.lineEdit_target_right.text())
            vel = int(self.lineEdit_vel_right.text())
            acc_dec = int(self.lineEdit_acc_right.text())
            wait = int(self.lineEdit_wait_right.text())
            
            self.motor_worker.send_command({
                'type': 'move',
                'target': target_deg,
                'vel': vel,
                'acc': acc_dec,
                'wait': wait
            })
            
        except ValueError:
            logging.error("Invalid input values for Command B")
            QtWidgets.QMessageBox.warning(self, "Input Error", 
                "Please enter valid numeric values for Command B parameters")
    
    def on_repeat_clicked(self):
        """반복 버튼 핸들러"""
        if not self.motor_connected:
            return
        
        if not self.repeat_running:
            # 반복 시작
            self.repeat_running = True
            self.repeat_waiting_complete = False
            
            try:
                status = self.motor_worker.get_status()
                current_pos = status.get('qdeg', 0.0)
                
                target_left = float(self.lineEdit_target_left.text())
                target_right = float(self.lineEdit_target_right.text())
                
                dist_left = abs(current_pos - target_left)
                dist_right = abs(current_pos - target_right)
                
                # 더 먼 쪽으로 먼저 이동
                if dist_left >= dist_right:
                    self.repeat_current_command = 'left'
                    self.label_repeat_status.setText("Running - Sending Command A")
                    self.send_repeat_command('left')
                else:
                    self.repeat_current_command = 'right'
                    self.label_repeat_status.setText("Running - Sending Command B")
                    self.send_repeat_command('right')
                
                self.pushButton_repeat.setText("STOP REPEAT")
                self.pushButton_repeat.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                
            except Exception as e:
                logging.error(f"Failed to start repeat mode: {e}")
                self.repeat_running = False
        else:
            # 반복 중지
            self.repeat_running = False
            self.repeat_waiting_complete = False
            self.pushButton_repeat.setText("START REPEAT")
            self.pushButton_repeat.setStyleSheet("background-color: green; color: white; font-weight: bold;")
            self.label_repeat_status.setText("Stopped")
            logging.info("Repeat mode stopped")
    
    def send_repeat_command(self, side: str):
        """반복 명령 전송"""
        try:
            if side == 'left':
                target_deg = float(self.lineEdit_target_left.text())
                vel = int(self.lineEdit_vel_left.text())
                acc_dec = int(self.lineEdit_acc_left.text())
                wait = int(self.lineEdit_wait_left.text())
            else:
                target_deg = float(self.lineEdit_target_right.text())
                vel = int(self.lineEdit_vel_right.text())
                acc_dec = int(self.lineEdit_acc_right.text())
                wait = int(self.lineEdit_wait_right.text())
            
            self.motor_worker.send_command({
                'type': 'move',
                'target': target_deg,
                'vel': vel,
                'acc': acc_dec,
                'wait': wait
            })
            self.repeat_waiting_complete = True
            
        except Exception as e:
            logging.error(f"Repeat command failed: {e}")
            self.repeat_running = False
            self.pushButton_repeat.setText("START REPEAT")
            self.pushButton_repeat.setStyleSheet("background-color: green; color: white; font-weight: bold;")
            self.label_repeat_status.setText("Stopped - Error")
    
    def read_wave_start_inputs(self):
        """GUI의 시작 각도/이동 속도 입력값 (시작 각도가 비어 있으면 None = 현재 위치에서 이어서)"""
        txt = self.lineEdit_wave_start.text().strip()
        start_angle = float(txt) if txt else None
        approach_vel = int(self.lineEdit_wave_approach_vel.text().strip() or 30)
        return start_angle, approach_vel

    def on_wave_save_clicked(self):
        """Wave 입력값을 config.yaml에 저장 (headless 서비스는 재시작 후 적용)"""
        try:
            start_angle, approach_vel = self.read_wave_start_inputs()
            values = {
                'amplitude': float(self.lineEdit_wave_amplitude.text()),
                'frequency': float(self.lineEdit_wave_frequency.text()),
                'velocity': int(self.lineEdit_wave_vel.text()),
                'acceleration': int(self.lineEdit_wave_acc.text()),
                'start_angle': start_angle,
                'approach_velocity': approach_vel,
            }
        except ValueError as e:
            QtWidgets.QMessageBox.warning(self, "Input Error", f"Wave 값이 올바르지 않습니다: {e}")
            return
        try:
            save_wave_config(values)
            self.config.setdefault('motor', {}).setdefault('wave', {}).update(values)
            logging.info(f"Wave config saved to config.yaml: {values}")
            self.label_wave_status.setText("Saved to config.yaml")
        except Exception as e:
            logging.error(f"Failed to save wave config: {e}")
            QtWidgets.QMessageBox.warning(self, "Save Error", f"config.yaml 저장 실패: {e}")

    def on_wave_clicked(self):
        """Wave motion 버튼 핸들러"""
        if not self.motor_connected:
            return
        
        if not self.wave_running:
            # Wave 시작
            try:
                amplitude = float(self.lineEdit_wave_amplitude.text())
                frequency = float(self.lineEdit_wave_frequency.text())
                vel = int(self.lineEdit_wave_vel.text())
                acc = int(self.lineEdit_wave_acc.text())
                start_angle, approach_vel = self.read_wave_start_inputs()
                # 시작 각도로 먼저 이동하므로 0° 위치 확인은 하지 않음
                
                self.motor_worker.send_command({
                    'type': 'wave_start',
                    'amplitude': amplitude,
                    'frequency': frequency,
                    'vel': vel,
                    'acc': acc,
                    'start_angle': start_angle,
                    'approach_vel': approach_vel
                })
                
                self.wave_running = True
                self.pushButton_wave.setText("STOP WAVE")
                self.pushButton_wave.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                self.label_wave_status.setText(f"Running - {frequency}Hz, Amp:{amplitude}°")
                logging.info(f"Wave motion started: {frequency}Hz, {amplitude}°")
                
            except ValueError as e:
                logging.error(f"Invalid wave motion parameters: {e}")
                QtWidgets.QMessageBox.warning(self, "Input Error", 
                    "Please enter valid numeric values for wave parameters")
        else:
            # Wave 정지 - 위치 체크 없음
            self.motor_worker.send_command({'type': 'wave_stop'})
            self.wave_running = False
            self.pushButton_wave.setText("START WAVE")
            self.pushButton_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
            self.label_wave_status.setText("Stopped")
            logging.info("Wave motion stopped")
    
    def on_train_homing_clicked(self):
        """Train homing 버튼 핸들러"""
        if not self.train_connected:
            return
        
        try:
            # config에서 homing 설정 읽기
            train_config = self.config.get('train', {})
            homing_config = train_config.get('homing', {})
            fast_velocity = homing_config.get('fast_velocity', -1000)
            slow_velocity = homing_config.get('slow_velocity', -100)
            current_threshold = homing_config.get('current_threshold', 1.0)
            
            self.train_worker.send_command({
                'type': 'start_homing',
                'fast_velocity': fast_velocity,
                'slow_velocity': slow_velocity,
                'current_threshold': current_threshold
            })
            
            logging.info(f"Train homing started: fast={fast_velocity}, slow={slow_velocity}, threshold={current_threshold}A")
            
        except Exception as e:
            logging.error(f"Train homing failed: {e}")
            QtWidgets.QMessageBox.warning(self, "Homing Error", 
                f"Failed to start homing: {e}")
    
    def on_train_profile_clicked(self):
        """Train profile 버튼 핸들러"""
        if not self.train_connected:
            return
        
        if not self.train_worker.stat.get('profile_running', False):
            try:
                # UI에서 값 읽기
                velocity = int(self.lineEdit_train_velocity.text())
                a_velocity = int(self.lineEdit_train_a_velocity.text())
                accel = int(self.lineEdit_train_accel.text())
                hold_time = float(self.lineEdit_train_hold.text())
                a_hold_time = float(self.lineEdit_train_a_hold.text())
                
                self.train_worker.send_command({
                    'type': 'start_profile',
                    'velocity': velocity,
                    'a_velocity': a_velocity,
                    'accel': accel,
                    'hold_time': hold_time,
                    'a_hold_time': a_hold_time,
                    'stop_time': 1.0,
                    'direction': 1
                })
                self.pushButton_train_profile.setText("STOP PROFILE")
                self.pushButton_train_profile.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                
                logging.info(f"Train profile started: v={velocity}, v_a={a_velocity}, accel={accel}, hold={hold_time}s, a_hold={a_hold_time}s")
                
            except ValueError as e:
                logging.error(f"Invalid train profile parameters: {e}")
                QtWidgets.QMessageBox.warning(self, "Input Error", 
                    "Please enter valid numeric values for train profile parameters")
        else:
            self.train_worker.send_command({'type': 'stop_profile'})
            self.pushButton_train_profile.setText("START PROFILE")
            self.pushButton_train_profile.setStyleSheet("background-color: green; color: white; font-weight: bold;")
    
    def on_train_wave_clicked(self):
        """Train wave motion 버튼 핸들러"""
        if not self.train_connected:
            return
        
        if not self.train_worker.stat.get('wave_running', False):
            try:
                amplitude = int(self.lineEdit_train_wave_amp.text())
                frequency = float(self.lineEdit_train_wave_freq.text())
                
                self.train_worker.send_command({
                    'type': 'wave_start',
                    'amplitude': amplitude,
                    'frequency': frequency
                })
                self.pushButton_train_wave.setText("STOP WAVE")
                self.pushButton_train_wave.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                
            except ValueError as e:
                logging.error(f"Invalid train wave parameters: {e}")
                QtWidgets.QMessageBox.warning(self, "Input Error", 
                    "Please enter valid numeric values for train wave parameters")
        else:
            self.train_worker.send_command({'type': 'wave_stop'})
            self.pushButton_train_wave.setText("START WAVE")
            self.pushButton_train_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
    
    def on_estop_clicked(self):
        """E-STOP 버튼 핸들러"""
        # Motor E-STOP
        if self.motor_connected and self.motor_worker:
            # Stop repeat mode
            if self.repeat_running:
                self.repeat_running = False
                self.repeat_waiting_complete = False
                self.pushButton_repeat.setText("START REPEAT")
                self.pushButton_repeat.setStyleSheet("background-color: green; color: white; font-weight: bold;")
                self.label_repeat_status.setText("Stopped by E-STOP")
            
            # Stop wave motion
            self.motor_worker.send_command({'type': 'wave_stop'})
            self.pushButton_wave.setText("START WAVE")
            self.pushButton_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
            self.label_wave_status.setText("Stopped by E-STOP")
            
            self.motor_worker.send_command({'type': 'estop'})
            logging.warning("Motor E-STOP!")
        
        # Train E-STOP
        if self.train_connected and self.train_worker:
            self.train_worker.send_command({'type': 'stop_profile'})
            self.pushButton_train_profile.setText("START PROFILE")
            self.pushButton_train_profile.setStyleSheet("background-color: green; color: white; font-weight: bold;")
            
            self.train_worker.send_command({'type': 'wave_stop'})
            self.pushButton_train_wave.setText("START WAVE")
            self.pushButton_train_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
            
            logging.warning("Train E-STOP!")
    
    def on_tick(self):
        """60Hz 타이머 콜백 - 모터 상태 업데이트"""
        # Motor 상태 업데이트
        if self.motor_connected and self.motor_worker:
            try:
                st = self.motor_worker.get_status()
                
                if st:
                    # 통신 상태 표시 (worker가 재연결 중이면 RECONNECTING)
                    link_ok = st.get("connected", True)
                    if link_ok != getattr(self, "_motor_link_shown", None):
                        if link_ok:
                            self.label_connect.setText("CONNECTED")
                            self.label_connect.setStyleSheet("color: green; font-weight: bold;")
                        else:
                            self.label_connect.setText("RECONNECTING")
                            self.label_connect.setStyleSheet("color: orange; font-weight: bold;")
                        self._motor_link_shown = link_ok

                    # 위치 정보 업데이트
                    if "qdeg" in st:
                        self.label_q.setText(f"{st['qdeg']:+7.3f}")
                    
                    # 속도 정보 업데이트
                    if "qdot" in st:
                        vel_deg_s = st["qdot"] * CNT2DEG
                        self.label_qdot.setText(f"{vel_deg_s:+7.3f}")
                    
                    # 토크 정보 업데이트
                    if "torque" in st:
                        self.label_torque.setText(str(st["torque"]))
                    
                    # 카운트 정보 업데이트
                    if "q" in st:
                        self.label_cnt.setText(f"{st['q']:+10d}")
                    
                    # 상태 플래그 업데이트
                    self.label_rdy.setText("●" if st.get("ready", False) else "")
                    self.label_run.setText("●" if st.get("run", False) else "")
                    self.label_err.setText("●" if st.get("error", False) else "")
                    self.label_hom.setText("●" if st.get("homing", False) else "")
                    
                    # PR 상태 업데이트 및 반복 로직
                    if "pr_status_text" in st:
                        pr_code = st.get("pr_status_code", 0)
                        pr_text = st["pr_status_text"]
                        self.label_pr_status.setText(f"0x{pr_code:04X}: {pr_text}")
                        
                        # 반복 모드 로직
                        if self.repeat_running and self.repeat_waiting_complete:
                            if 0x0000 <= pr_code <= 0x000F:
                                if pr_code != self.last_pr_status_code or self.last_pr_status_code > 0x000F:
                                    self.repeat_waiting_complete = False
                                    
                                    # 다음 명령 전환
                                    if self.repeat_current_command == 'left':
                                        self.repeat_current_command = 'right'
                                        self.label_repeat_status.setText("Running - Sending Command B")
                                        self.send_repeat_command('right')
                                    else:
                                        self.repeat_current_command = 'left'
                                        self.label_repeat_status.setText("Running - Sending Command A")
                                        self.send_repeat_command('left')
                        
                        self.last_pr_status_code = pr_code
                    
                    # Motor run 상태를 Arduino worker에 전달
                    motor_running = st.get('run', False)
                    if self.arduino_worker:
                        self.arduino_worker.update_motor_run_status(motor_running)
                    
                    # Track motor RUN state changes - stop train and exit if RUN goes false
                    if self.last_motor_run_state is not None and self.last_motor_run_state == True and motor_running == False:
                        logging.warning("MOTOR RUN DEACTIVATED: Stopping train and exiting program...")
                        # Stop train
                        if self.train_worker:
                            self.train_worker.send_command({'type': 'stop_profile'})
                            self.train_worker.send_command({'type': 'wave_stop'})
                            logging.info("Train stopped")
                        # Exit program
                        QtWidgets.QApplication.quit()
                    
                    self.last_motor_run_state = motor_running
                    
            except Exception as e:
                logging.error(f"Motor status update error: {e}")
        
        # Train 상태 업데이트
        if self.train_connected and self.train_worker:
            try:
                train_st = self.train_worker.get_status()
                
                if train_st:
                    if "pos_integrated" in train_st:
                        self.label_train_pos.setText(f"{train_st['pos_integrated']:+8.2f}")
                    
                    if "velocity" in train_st:
                        self.label_train_vel.setText(f"{train_st['velocity']:+8.0f}")
                    
                    if "current" in train_st:
                        self.label_train_cur.setText(f"{train_st['current']:5.2f}")
                    
                    if "phase" in train_st:
                        self.label_train_phase.setText(train_st['phase'])
                    
            except Exception as e:
                logging.error(f"Train status update error: {e}")
        
        # Arduino 상태 업데이트
        if self.arduino_connected and self.arduino_worker:
            try:
                arduino_st = self.arduino_worker.get_status()
                
                if arduino_st:
                    if "switch_states" in arduino_st:
                        switch_val = arduino_st['switch_states']

                        # def parse_switches(enc):
                        #     return {
                        #         "di1": bool((enc >> 0) & 1),
                        #         "di2": bool((enc >> 1) & 1),
                        #         "di3": bool((enc >> 2) & 1),
                        #     }
                        
                        # switches = parse_switches(switch_val)
                        # print(switches)

                        # Bit 0
                        bit0 = switch_val & 0x01
                        self.label_arduino_bit0.setText(str(bit0))
                        if bit0 == 1:
                            self.label_arduino_bit0.setStyleSheet("font-size: 18pt; font-weight: bold; color: green;")
                        else:
                            self.label_arduino_bit0.setStyleSheet("font-size: 18pt; font-weight: bold; color: red;")
                        
                        # Bit 1
                        bit1 = (switch_val >> 1) & 0x01
                        self.label_arduino_bit1.setText(str(bit1))
                        if bit1 == 1:
                            self.label_arduino_bit1.setStyleSheet("font-size: 18pt; font-weight: bold; color: green;")
                        else:
                            self.label_arduino_bit1.setStyleSheet("font-size: 18pt; font-weight: bold; color: red;")

                        # Bit 2
                        bit2 = (switch_val >> 2) & 0x01
                        self.label_arduino_bit2.setText(str(bit2))
                        if bit2 == 1:
                            self.label_arduino_bit2.setStyleSheet("font-size: 18pt; font-weight: bold; color: green;")
                        else:
                            self.label_arduino_bit2.setStyleSheet("font-size: 18pt; font-weight: bold; color: red;")
                        
                        # print(switch_val)

                        # Train worker에 switch status 전달
                        if self.train_connected and self.train_worker:
                            self.train_worker.send_command({
                                'type': 'update_switch_status',
                                'switch_status': switch_val
                            })
                        
                        # Bit2 토글 처리
                        if bit2 != self.last_bit2_state:
                            # Bit2 상태 변경 감지
                            self.last_bit2_state = bit2
                            
                            # Motor RUN 상태 확인
                            motor_running = False
                            motor_homing_done = False
                            train_homing_done = False
                            
                            if self.motor_worker:
                                motor_st = self.motor_worker.get_status()
                                motor_running = motor_st.get('run', False)
                                motor_homing_done = motor_st.get('homing', False)
                            
                            if self.train_worker:
                                train_st = self.train_worker.get_status()
                                phase = train_st.get('phase', '')
                                train_homing_done = 'HOMING' not in phase
                            
                            if bit2 == 1:
                                # auto_homing_enabled=False일 때: bit2로 homing 시작
                                if not self.auto_homing_enabled and not self.auto_homing_triggered:
                                    all_connected = (self.motor_connected and self.train_connected and self.arduino_connected)
                                    if all_connected and motor_running:
                                        self.auto_homing_triggered = True
                                        logging.info("BIT2 HOMING: Starting homing sequence...")
                                        
                                        # Motor homing 시작
                                        if self.motor_worker:
                                            self.motor_worker.send_command({'type': 'homing'})
                                            logging.info("BIT2 HOMING: Motor homing started")
                                        
                                        # Train homing 시작
                                        if self.train_worker:
                                            train_config = self.config.get('train', {})
                                            homing_config = train_config.get('homing', {})
                                            fast_velocity = homing_config.get('fast_velocity', -1000)
                                            slow_velocity = homing_config.get('slow_velocity', -100)
                                            current_threshold = homing_config.get('current_threshold', 1.0)
                                            
                                            self.train_worker.send_command({
                                                'type': 'start_homing',
                                                'fast_velocity': fast_velocity,
                                                'slow_velocity': slow_velocity,
                                                'current_threshold': current_threshold
                                            })
                                            logging.info("BIT2 HOMING: Train homing started")
                                
                                # Bit2 = 1: Motor wave & Train profile 시작 (homing 완료 후에만)
                                elif motor_running and motor_homing_done and train_homing_done:
                                    logging.info("BIT2 ON: Starting motor wave and train profile...")
                                    
                                    # Motor wave motion 시작
                                    if self.motor_worker and not self.wave_running:
                                        try:
                                            amplitude = float(self.lineEdit_wave_amplitude.text())
                                            frequency = float(self.lineEdit_wave_frequency.text())
                                            vel = int(self.lineEdit_wave_vel.text())
                                            acc = int(self.lineEdit_wave_acc.text())
                                            start_angle, approach_vel = self.read_wave_start_inputs()
                                            
                                            self.motor_worker.send_command({
                                                'type': 'wave_start',
                                                'amplitude': amplitude,
                                                'frequency': frequency,
                                                'vel': vel,
                                                'acc': acc,
                                                'start_angle': start_angle,
                                                'approach_vel': approach_vel
                                            })
                                            self.wave_running = True
                                            self.pushButton_wave.setText("STOP WAVE")
                                            self.pushButton_wave.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                                            logging.info(f"BIT2: Motor wave started ({frequency}Hz, {amplitude}°)")
                                        except Exception as e:
                                            logging.error(f"BIT2: Motor wave start failed: {e}")
                                    
                                    # Train velocity profile 시작
                                    if self.train_worker and not self.train_worker.stat.get('profile_running', False):
                                        try:
                                            velocity = int(self.lineEdit_train_velocity.text())
                                            a_velocity = int(self.lineEdit_train_a_velocity.text())
                                            accel = int(self.lineEdit_train_accel.text())
                                            hold_time = float(self.lineEdit_train_hold.text())
                                            a_hold_time = float(self.lineEdit_train_a_hold.text())
                                            
                                            self.train_worker.send_command({
                                                'type': 'start_profile',
                                                'velocity': velocity,
                                                'a_velocity': a_velocity,
                                                'accel': accel,
                                                'hold_time': hold_time,
                                                'a_hold_time': a_hold_time,
                                                'stop_time': 1.0,
                                                'direction': 1
                                            })
                                            self.pushButton_train_profile.setText("STOP PROFILE")
                                            self.pushButton_train_profile.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                                            logging.info(f"BIT2: Train profile started (v={velocity}, a={a_velocity})")
                                        except Exception as e:
                                            logging.error(f"BIT2: Train profile start failed: {e}")
                                else:
                                    logging.warning("BIT2 ON: Waiting for Motor RUN state...")
                                    
                            else:
                                # Bit2 = 0: 모든 동작 정지
                                logging.info("BIT2 OFF: Stopping motor wave and train profile...")
                                
                                # Motor wave 정지
                                if self.motor_worker and self.wave_running:
                                    self.motor_worker.send_command({'type': 'wave_stop'})
                                    self.wave_running = False
                                    self.pushButton_wave.setText("START WAVE")
                                    self.pushButton_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
                                    logging.info("BIT2: Motor wave stopped")
                                
                                # Train profile 정지
                                if self.train_worker and self.train_worker.stat.get('profile_running', False):
                                    self.train_worker.send_command({'type': 'stop_profile'})
                                    self.pushButton_train_profile.setText("START PROFILE")
                                    self.pushButton_train_profile.setStyleSheet("background-color: green; color: white; font-weight: bold;")
                                    logging.info("BIT2: Train profile stopped")
                    
            except Exception as e:
                logging.error(f"Arduino status update error: {e}")
        
        # State machine for LED control
        if self.arduino_worker:
            current_time = time.time()
            all_connected = (self.motor_connected and self.train_connected and self.arduino_connected)
            
            # Get motor and train status
            motor_running = False
            motor_homing_done = False
            train_homing_done = False
            
            if self.motor_worker:
                motor_st = self.motor_worker.get_status()
                motor_running = motor_st.get('run', False)
                motor_homing_done = motor_st.get('homing', False)
            
            if self.train_worker:
                train_st = self.train_worker.get_status()
                phase = train_st.get('phase', '')
                train_homing_done = 'HOMING' not in phase
            
            # State transitions
            prev_state = self.system_state
            
            if not all_connected:
                # State 1: Waiting for all components to connect
                self.system_state = "WAITING_CONNECTION"
            elif all_connected and not motor_running:
                # State 2: All connected but motor not running yet
                self.system_state = "CONNECTED_WAITING_RUN"
            elif motor_running and not (motor_homing_done and train_homing_done):
                # State 3: Motor running, homing in progress
                self.system_state = "HOMING"
            elif motor_running and motor_homing_done and train_homing_done:
                # State 4: Homing completed, ready for operation
                self.system_state = "READY"
            
            # Log state change
            if prev_state != self.system_state:
                logging.info(f"STATE CHANGE: {prev_state} -> {self.system_state}")
                
                # Print detailed LED mode information
                if self.system_state == "WAITING_CONNECTION":
                    print(f"\n[LED MODE] State: WAITING_CONNECTION - Pattern: 0.33s ON, 0.33s OFF, 0.33s ON, 1.0s OFF")
                    logging.info("LED MODE: Pattern - 0.33s ON, 0.33s OFF, 0.33s ON, 1.0s OFF (waiting for connections)")
                elif self.system_state == "CONNECTED_WAITING_RUN":
                    print(f"\n[LED MODE] State: CONNECTED_WAITING_RUN - Pattern: 1s ON, 1s OFF")
                    logging.info("LED MODE: Pattern - 1s ON, 1s OFF (waiting for motor RUN)")
                elif self.system_state == "HOMING":
                    print(f"\n[LED MODE] State: HOMING - Pattern: 0.33s ON, 0.33s OFF (repeat)")
                    logging.info("LED MODE: Pattern - 0.33s ON, 0.33s OFF (homing in progress)")
                elif self.system_state == "READY":
                    print(f"\n[LED MODE] State: READY - LED stays ON (solid)")
                    logging.info("LED MODE: LED solid ON (system ready)")
                
                self.last_blink_time = current_time
                self.led_blink_state = 0
                self.led_pattern_step = 0
            
            # LED control based on state
            if self.system_state == "WAITING_CONNECTION":
                # Pattern: 0.33s ON, 0.33s OFF, 0.33s ON, 1.0s OFF
                # Steps: 0=ON(0.33), 1=OFF(0.33), 2=ON(0.33), 3=OFF(1.0)
                elapsed = current_time - self.last_blink_time
                
                if self.led_pattern_step == 0 and elapsed >= 0.33:
                    # Step 0 -> 1: Turn OFF
                    self.arduino_worker.set_signal(0)
                    self.led_pattern_step = 1
                    self.last_blink_time = current_time
                elif self.led_pattern_step == 1 and elapsed >= 0.33:
                    # Step 1 -> 2: Turn ON
                    self.arduino_worker.set_signal(1)
                    self.led_pattern_step = 2
                    self.last_blink_time = current_time
                elif self.led_pattern_step == 2 and elapsed >= 0.33:
                    # Step 2 -> 3: Turn OFF
                    self.arduino_worker.set_signal(0)
                    self.led_pattern_step = 3
                    self.last_blink_time = current_time
                elif self.led_pattern_step == 3 and elapsed >= 1.0:
                    # Step 3 -> 0: Turn ON (restart pattern)
                    self.arduino_worker.set_signal(1)
                    self.led_pattern_step = 0
                    self.last_blink_time = current_time
                elif self.led_pattern_step not in [0, 1, 2, 3]:
                    # Initialize if step is invalid
                    self.arduino_worker.set_signal(1)
                    self.led_pattern_step = 0
                    self.last_blink_time = current_time
                    
            elif self.system_state == "CONNECTED_WAITING_RUN":
                # Pattern: 1s ON, 1s OFF
                elapsed = current_time - self.last_blink_time
                
                if self.led_pattern_step == 0 and elapsed >= 1.0:
                    # Turn OFF
                    self.arduino_worker.set_signal(0)
                    self.led_pattern_step = 1
                    self.last_blink_time = current_time
                elif self.led_pattern_step == 1 and elapsed >= 1.0:
                    # Turn ON
                    self.arduino_worker.set_signal(1)
                    self.led_pattern_step = 0
                    self.last_blink_time = current_time
                elif self.led_pattern_step not in [0, 1]:
                    # Initialize
                    self.arduino_worker.set_signal(1)
                    self.led_pattern_step = 0
                    self.last_blink_time = current_time
                    
            elif self.system_state == "HOMING":
                # Pattern: 0.33s ON, 0.33s OFF (repeat)
                elapsed = current_time - self.last_blink_time
                
                if self.led_pattern_step == 0 and elapsed >= 0.33:
                    # Turn OFF
                    self.arduino_worker.set_signal(0)
                    self.led_pattern_step = 1
                    self.last_blink_time = current_time
                elif self.led_pattern_step == 1 and elapsed >= 0.33:
                    # Turn ON
                    self.arduino_worker.set_signal(1)
                    self.led_pattern_step = 0
                    self.last_blink_time = current_time
                elif self.led_pattern_step not in [0, 1]:
                    # Initialize
                    self.arduino_worker.set_signal(1)
                    self.led_pattern_step = 0
                    self.last_blink_time = current_time
                    
            elif self.system_state == "READY":
                # LED stays ON
                self.arduino_worker.set_signal(1)
    
    def closeEvent(self, event):
        """애플리케이션 종료 시 정리"""
        logging.info("Application closing...")
        
        # 재시도 타이머 중지
        if hasattr(self, 'retry_timer'):
            self.retry_timer.stop()
        
        # Disconnect all devices
        if self.motor_worker:
            self.motor_worker.stop()
        if self.train_worker:
            self.train_worker.stop()
        
        if self.arduino_connected and self.arduino_worker:
            self.arduino_worker.stop()
        
        event.accept()
        logging.info("Application closed")


class CoreWorker:
    """Core worker logic shared between GUI and headless modes"""
    def __init__(self, auto_homing_enabled, config):
        self.auto_homing_enabled = auto_homing_enabled
        self.config = config
        self.motor_worker = None
        self.train_worker = None
        self.arduino_worker = None
        self.motor_connected = False
        self.train_connected = False
        self.arduino_connected = False
        self.auto_homing_triggered = False
        
        # LED state machine
        self.system_state = "WAITING_CONNECTION"
        self.led_blink_state = 0
        self.last_blink_time = 0
        self.led_pattern_step = 0
    
    def connect_motor(self):
        """Connect to motor"""
        try:
            motor_config = self.config.get('motor', {})
            port = motor_config.get('port', '/dev/ttyMOTOR')
            baudrate = motor_config.get('baudrate', 38400)
            tick = motor_config.get('tick', 0.016)
            
            stop_worker(self.motor_worker)  # 이전 워커가 남아 있으면 먼저 정리
            self.motor_worker = MotorWorker(port, baudrate, tick, recording=self.config.get('recording'))
            self.motor_worker.start()
            wait_status(self.motor_worker, 2.0)  # 첫 상태 수신까지 최대 2초 대기 (고정 대기 시 중복 워커 생성 방지)
            
            if self.motor_worker.get_status():
                self.motor_connected = True
                logging.info(f"Motor connected on {port}")
                return True
        except Exception as e:
            logging.error(f"Motor connection failed: {e}")
            self.motor_connected = False
            if self.motor_worker:
                try:
                    self.motor_worker.stop()
                except:
                    pass
                self.motor_worker = None
        return False
    
    def connect_train(self):
        """Connect to train"""
        try:
            train_config = self.config.get('train', {})
            channel = train_config.get('channel', 'can0')
            motor_id = train_config.get('motor_id', 104)
            tick = train_config.get('tick', 0.0025)
            
            stop_worker(self.train_worker)  # 이전 워커가 남아 있으면 먼저 정리
            self.train_worker = TrainWorker(channel, motor_id, tick, train_config=train_config, recording=self.config.get('recording'))
            self.train_worker.start()
            wait_status(self.train_worker, 2.0)  # 첫 상태 수신까지 최대 2초 대기 (고정 대기 시 중복 워커 생성 방지)
            
            if self.train_worker.get_status():
                self.train_connected = True
                logging.info(f"Train connected on {channel}")
                return True
        except Exception as e:
            logging.error(f"Train connection failed: {e}")
            self.train_connected = False
            if self.train_worker:
                try:
                    self.train_worker.stop()
                except:
                    pass
                self.train_worker = None
        return False
    
    def connect_arduino(self):
        """Connect to Arduino"""
        try:
            arduino_config = self.config.get('arduino', {})
            port = arduino_config.get('port', '/dev/ttyARDUINO')
            baudrate = arduino_config.get('baudrate', 115200)
            tick = arduino_config.get('tick', 0.01)
            
            stop_worker(self.arduino_worker)  # 이전 워커가 남아 있으면 먼저 정리
            self.arduino_worker = ArduinoWorker(port=port, baudrate=baudrate, tick=tick)
            if self.arduino_worker.connect():
                self.arduino_worker.start()
                self.arduino_connected = True
                logging.info(f"Arduino connected on {port}")
                return True
        except Exception as e:
            logging.error(f"Arduino connection failed: {e}")
            self.arduino_connected = False
            if self.arduino_worker:
                try:
                    self.arduino_worker.stop()
                except:
                    pass
                self.arduino_worker = None
        return False
    
    def retry_connections(self):
        """Retry failed connections"""
        if not self.motor_connected:
            logging.info("Retrying motor connection...")
            self.connect_motor()
        
        if not self.train_connected:
            logging.info("Retrying train connection...")
            self.connect_train()
        
        if not self.arduino_connected:
            logging.info("Retrying Arduino connection...")
            self.connect_arduino()
        
        # Auto homing trigger
        if self.auto_homing_enabled and not self.auto_homing_triggered:
            if self.motor_connected and self.train_connected and self.motor_worker:
                motor_st = self.motor_worker.get_status()
                if motor_st and motor_st.get('run', False):
                    self.auto_homing_triggered = True
                    logging.info("AUTO HOMING: Starting homing sequence...")
                    
                    self.motor_worker.send_command({'type': 'homing'})
                    
                    if self.train_worker:
                        train_config = self.config.get('train', {})
                        homing_config = train_config.get('homing', {})
                        self.train_worker.send_command({
                            'type': 'start_homing',
                            'fast_velocity': homing_config.get('fast_velocity', -1000),
                            'slow_velocity': homing_config.get('slow_velocity', -100),
                            'current_threshold': homing_config.get('current_threshold', 1.0)
                        })
    
    def update_motor_run_status(self):
        """Update motor run status to Arduino worker"""
        if self.motor_connected and self.motor_worker and self.arduino_worker:
            motor_st = self.motor_worker.get_status()
            if motor_st:
                motor_running = motor_st.get('run', False)
                self.arduino_worker.update_motor_run_status(motor_running)
    
    def process_arduino_switches(self):
        """Process Arduino switch states - returns switch_val or None"""
        if not self.arduino_connected or not self.arduino_worker:
            return None
        
        arduino_st = self.arduino_worker.get_status()
        if arduino_st and "switch_states" in arduino_st:
            switch_val = arduino_st['switch_states']
            
            # Send switch status to train worker
            if self.train_connected and self.train_worker:
                self.train_worker.send_command({
                    'type': 'update_switch_status',
                    'switch_status': switch_val
                })
            
            return switch_val
        return None
    
    def update_led_state(self):
        """Update LED state machine"""
        if not self.arduino_worker:
            return
        
        current_time = time.time()
        all_connected = (self.motor_connected and self.train_connected and self.arduino_connected)
        
        # Get motor and train status
        motor_running = False
        motor_homing_done = False
        train_homing_done = False
        
        if self.motor_worker:
            motor_st = self.motor_worker.get_status()
            motor_running = motor_st.get('run', False) if motor_st else False
            motor_homing_done = motor_st.get('homing', False) if motor_st else False
        
        if self.train_worker:
            train_st = self.train_worker.get_status()
            if train_st:
                phase = train_st.get('phase', '')
                train_homing_done = 'HOMING' not in phase
        
        # State transitions
        prev_state = self.system_state
        
        if not all_connected:
            self.system_state = "WAITING_CONNECTION"
        elif all_connected and not motor_running:
            self.system_state = "CONNECTED_WAITING_RUN"
        elif motor_running and not (motor_homing_done and train_homing_done):
            self.system_state = "HOMING"
        elif motor_running and motor_homing_done and train_homing_done:
            self.system_state = "READY"
        
        # Log state change
        if prev_state != self.system_state:
            logging.info(f"STATE CHANGE: {prev_state} -> {self.system_state}")
            
            if self.system_state == "WAITING_CONNECTION":
                print(f"\n[LED MODE] State: WAITING_CONNECTION - Pattern: 0.33s ON, 0.33s OFF, 0.33s ON, 1.0s OFF")
                logging.info("LED MODE: Pattern - 0.33s ON, 0.33s OFF, 0.33s ON, 1.0s OFF (waiting for connections)")
            elif self.system_state == "CONNECTED_WAITING_RUN":
                print(f"\n[LED MODE] State: CONNECTED_WAITING_RUN - Pattern: 1s ON, 1s OFF")
                logging.info("LED MODE: Pattern - 1s ON, 1s OFF (waiting for motor RUN)")
            elif self.system_state == "HOMING":
                print(f"\n[LED MODE] State: HOMING - Pattern: 0.33s ON, 0.33s OFF (repeat)")
                logging.info("LED MODE: Pattern - 0.33s ON, 0.33s OFF (homing in progress)")
            elif self.system_state == "READY":
                print(f"\n[LED MODE] State: READY - LED stays ON (solid)")
                logging.info("LED MODE: LED solid ON (system ready)")
            
            self.last_blink_time = current_time
            self.led_blink_state = 0
            self.led_pattern_step = 0
        
        # LED control based on state
        if self.system_state == "WAITING_CONNECTION":
            elapsed = current_time - self.last_blink_time
            if self.led_pattern_step == 0 and elapsed >= 0.33:
                self.arduino_worker.set_signal(0)
                self.led_pattern_step = 1
                self.last_blink_time = current_time
            elif self.led_pattern_step == 1 and elapsed >= 0.33:
                self.arduino_worker.set_signal(1)
                self.led_pattern_step = 2
                self.last_blink_time = current_time
            elif self.led_pattern_step == 2 and elapsed >= 0.33:
                self.arduino_worker.set_signal(0)
                self.led_pattern_step = 3
                self.last_blink_time = current_time
            elif self.led_pattern_step == 3 and elapsed >= 1.0:
                self.arduino_worker.set_signal(1)
                self.led_pattern_step = 0
                self.last_blink_time = current_time
            elif self.led_pattern_step not in [0, 1, 2, 3]:
                self.arduino_worker.set_signal(1)
                self.led_pattern_step = 0
                self.last_blink_time = current_time
        elif self.system_state == "CONNECTED_WAITING_RUN":
            elapsed = current_time - self.last_blink_time
            if self.led_pattern_step == 0 and elapsed >= 1.0:
                self.arduino_worker.set_signal(0)
                self.led_pattern_step = 1
                self.last_blink_time = current_time
            elif self.led_pattern_step == 1 and elapsed >= 1.0:
                self.arduino_worker.set_signal(1)
                self.led_pattern_step = 0
                self.last_blink_time = current_time
            elif self.led_pattern_step not in [0, 1]:
                self.arduino_worker.set_signal(1)
                self.led_pattern_step = 0
                self.last_blink_time = current_time
        elif self.system_state == "HOMING":
            elapsed = current_time - self.last_blink_time
            if self.led_pattern_step == 0 and elapsed >= 0.33:
                self.arduino_worker.set_signal(0)
                self.led_pattern_step = 1
                self.last_blink_time = current_time
            elif self.led_pattern_step == 1 and elapsed >= 0.33:
                self.arduino_worker.set_signal(1)
                self.led_pattern_step = 0
                self.last_blink_time = current_time
            elif self.led_pattern_step not in [0, 1]:
                self.arduino_worker.set_signal(1)
                self.led_pattern_step = 0
                self.last_blink_time = current_time
        elif self.system_state == "READY":
            self.arduino_worker.set_signal(1)
    
    def stop(self):
        """Stop all workers"""
        if self.motor_worker:
            self.motor_worker.stop()
        if self.train_worker:
            self.train_worker.stop()
        if self.arduino_worker:
            self.arduino_worker.stop()


def main():
    """메인 진입점"""
    # Parse command line arguments
    parser = argparse.ArgumentParser(description='Project Jellyfish GUI Application')
    parser.add_argument('--homing', action='store_true', 
                        help='Enable automatic homing on startup (default: enabled)')
    parser.add_argument('--no-homing', action='store_true',
                        help='Disable automatic homing (use bit2 switch to trigger homing)')
    parser.add_argument('--headless', action='store_true',
                        help='Run in headless mode without GUI')
    
    args = parser.parse_args()
    
    # Determine auto_homing_enabled (default True unless --no-homing is specified)
    auto_homing_enabled = not args.no_homing
    
    if args.headless:
        # Headless mode: Run without GUI
        logging.basicConfig(
            level=logging.INFO,
            format='%(asctime)s - %(levelname)s - %(message)s',
            datefmt='%Y-%m-%d %H:%M:%S'
        )
        logging.info(f"Starting in headless mode (auto_homing={'enabled' if auto_homing_enabled else 'disabled'})")
        
        # Create headless worker using shared core
        class HeadlessWorker:
            def __init__(self, auto_homing_enabled):
                self.auto_homing_enabled = auto_homing_enabled
                self.config = load_config()
                self.motor_worker = None
                self.train_worker = None
                self.arduino_worker = None
                self.motor_connected = False
                self.train_connected = False
                self.arduino_connected = False
                self.auto_homing_triggered = False
                self.homing_trigger_time = None   # 홈잉 명령 시각
                self.sequence_running = False     # bit2로 wave/profile 시작했는지
                self.last_wait_log = 0.0
                
                # LED state machine
                self.system_state = "WAITING_CONNECTION"
                self.led_blink_state = 0
                self.last_blink_time = 0
                self.led_pattern_step = 0
                
                # Bit2 toggle tracking
                self.last_bit2_state = 0
                
                # Motor RUN state tracking
                self.last_motor_run_state = None
                
            def connect_all(self):
                """Connect to all devices"""
                # Connect motor
                try:
                    motor_config = self.config.get('motor', {})
                    port = motor_config.get('port', '/dev/ttyMOTOR')
                    baudrate = motor_config.get('baudrate', 38400)
                    tick = motor_config.get('tick', 0.016)
                    
                    stop_worker(self.motor_worker)  # 이전 워커가 남아 있으면 먼저 정리
                    self.motor_worker = MotorWorker(port, baudrate, tick, recording=self.config.get('recording'))
                    self.motor_worker.start()
                    wait_status(self.motor_worker, 2.0)  # 첫 상태 수신까지 최대 2초 대기 (고정 대기 시 중복 워커 생성 방지)
                    
                    if self.motor_worker.get_status():
                        self.motor_connected = True
                        logging.info(f"Motor connected on {port}")
                except Exception as e:
                    logging.error(f"Motor connection failed: {e}")
                
                # Connect train
                try:
                    train_config = self.config.get('train', {})
                    channel = train_config.get('channel', 'can0')
                    motor_id = train_config.get('motor_id', 104)
                    tick = train_config.get('tick', 0.0025)
                    
                    stop_worker(self.train_worker)  # 이전 워커가 남아 있으면 먼저 정리
                    self.train_worker = TrainWorker(channel, motor_id, tick, train_config=train_config, recording=self.config.get('recording'))
                    self.train_worker.start()
                    wait_status(self.train_worker, 2.0)  # 첫 상태 수신까지 최대 2초 대기 (고정 대기 시 중복 워커 생성 방지)
                    
                    if self.train_worker.get_status():
                        self.train_connected = True
                        logging.info(f"Train connected on {channel}")
                except Exception as e:
                    logging.error(f"Train connection failed: {e}")
                
                # Connect arduino
                try:
                    arduino_config = self.config.get('arduino', {})
                    port = arduino_config.get('port', '/dev/ttyARDUINO')
                    baudrate = arduino_config.get('baudrate', 115200)
                    tick = arduino_config.get('tick', 0.01)
                    
                    stop_worker(self.arduino_worker)  # 이전 워커가 남아 있으면 먼저 정리
                    self.arduino_worker = ArduinoWorker(port=port, baudrate=baudrate, tick=tick)
                    if self.arduino_worker.connect():
                        self.arduino_worker.start()
                        self.arduino_connected = True
                        logging.info(f"Arduino connected on {port}")
                except Exception as e:
                    logging.error(f"Arduino connection failed: {e}")
            
            def update_led_state(self):
                """Update LED state machine"""
                if not self.arduino_worker:
                    return
                
                current_time = time.time()
                all_connected = (self.motor_connected and self.train_connected and self.arduino_connected)
                
                # Get motor and train status
                motor_running = False
                motor_homing_done = False
                train_homing_done = False
                
                if self.motor_worker:
                    motor_st = self.motor_worker.get_status()
                    motor_running = motor_st.get('run', False) if motor_st else False
                    motor_homing_done = motor_st.get('homing', False) if motor_st else False
                
                if self.train_worker:
                    train_st = self.train_worker.get_status()
                    if train_st:
                        phase = train_st.get('phase', '')
                        train_homing_done = 'HOMING' not in phase
                
                # State transitions
                prev_state = self.system_state
                
                if not all_connected:
                    self.system_state = "WAITING_CONNECTION"
                elif all_connected and not motor_running:
                    self.system_state = "CONNECTED_WAITING_RUN"
                elif motor_running and not (motor_homing_done and train_homing_done):
                    self.system_state = "HOMING"
                elif motor_running and motor_homing_done and train_homing_done:
                    self.system_state = "READY"
                
                # Log state change
                if prev_state != self.system_state:
                    logging.info(f"STATE CHANGE: {prev_state} -> {self.system_state}")
                    
                    if self.system_state == "WAITING_CONNECTION":
                        print(f"\n[LED MODE] State: WAITING_CONNECTION - Pattern: 0.33s ON, 0.33s OFF, 0.33s ON, 1.0s OFF")
                        logging.info("LED MODE: Pattern - 0.33s ON, 0.33s OFF, 0.33s ON, 1.0s OFF (waiting for connections)")
                    elif self.system_state == "CONNECTED_WAITING_RUN":
                        print(f"\n[LED MODE] State: CONNECTED_WAITING_RUN - Pattern: 1s ON, 1s OFF")
                        logging.info("LED MODE: Pattern - 1s ON, 1s OFF (waiting for motor RUN)")
                    elif self.system_state == "HOMING":
                        print(f"\n[LED MODE] State: HOMING - Pattern: 0.33s ON, 0.33s OFF (repeat)")
                        logging.info("LED MODE: Pattern - 0.33s ON, 0.33s OFF (homing in progress)")
                    elif self.system_state == "READY":
                        print(f"\n[LED MODE] State: READY - LED stays ON (solid)")
                        logging.info("LED MODE: LED solid ON (system ready)")
                    
                    self.last_blink_time = current_time
                    self.led_blink_state = 0
                    self.led_pattern_step = 0
                
                # LED control based on state
                if self.system_state == "WAITING_CONNECTION":
                    elapsed = current_time - self.last_blink_time
                    if self.led_pattern_step == 0 and elapsed >= 0.33:
                        self.arduino_worker.set_signal(0)
                        self.led_pattern_step = 1
                        self.last_blink_time = current_time
                    elif self.led_pattern_step == 1 and elapsed >= 0.33:
                        self.arduino_worker.set_signal(1)
                        self.led_pattern_step = 2
                        self.last_blink_time = current_time
                    elif self.led_pattern_step == 2 and elapsed >= 0.33:
                        self.arduino_worker.set_signal(0)
                        self.led_pattern_step = 3
                        self.last_blink_time = current_time
                    elif self.led_pattern_step == 3 and elapsed >= 1.0:
                        self.arduino_worker.set_signal(1)
                        self.led_pattern_step = 0
                        self.last_blink_time = current_time
                    elif self.led_pattern_step not in [0, 1, 2, 3]:
                        self.arduino_worker.set_signal(1)
                        self.led_pattern_step = 0
                        self.last_blink_time = current_time
                        
                elif self.system_state == "CONNECTED_WAITING_RUN":
                    elapsed = current_time - self.last_blink_time
                    if self.led_pattern_step == 0 and elapsed >= 1.0:
                        self.arduino_worker.set_signal(0)
                        self.led_pattern_step = 1
                        self.last_blink_time = current_time
                    elif self.led_pattern_step == 1 and elapsed >= 1.0:
                        self.arduino_worker.set_signal(1)
                        self.led_pattern_step = 0
                        self.last_blink_time = current_time
                    elif self.led_pattern_step not in [0, 1]:
                        self.arduino_worker.set_signal(1)
                        self.led_pattern_step = 0
                        self.last_blink_time = current_time
                        
                elif self.system_state == "HOMING":
                    elapsed = current_time - self.last_blink_time
                    if self.led_pattern_step == 0 and elapsed >= 0.33:
                        self.arduino_worker.set_signal(0)
                        self.led_pattern_step = 1
                        self.last_blink_time = current_time
                    elif self.led_pattern_step == 1 and elapsed >= 0.33:
                        self.arduino_worker.set_signal(1)
                        self.led_pattern_step = 0
                        self.last_blink_time = current_time
                    elif self.led_pattern_step not in [0, 1]:
                        self.arduino_worker.set_signal(1)
                        self.led_pattern_step = 0
                        self.last_blink_time = current_time
                        
                elif self.system_state == "READY":
                    self.arduino_worker.set_signal(1)
            
            def retry_connections(self):
                """Retry failed connections"""
                # Motor reconnection
                if not self.motor_connected:
                    logging.info("Retrying motor connection...")
                    try:
                        motor_config = self.config.get('motor', {})
                        port = motor_config.get('port', '/dev/ttyMOTOR')
                        baudrate = motor_config.get('baudrate', 38400)
                        tick = motor_config.get('tick', 0.016)
                        
                        stop_worker(self.motor_worker)  # 이전 워커가 남아 있으면 먼저 정리
                        self.motor_worker = MotorWorker(port, baudrate, tick, recording=self.config.get('recording'))
                        self.motor_worker.start()
                        wait_status(self.motor_worker, 2.0)  # 첫 상태 수신까지 최대 2초 대기 (고정 대기 시 중복 워커 생성 방지)
                        
                        if self.motor_worker.get_status():
                            self.motor_connected = True
                            logging.info(f"Motor connected on {port}")
                    except Exception as e:
                        logging.error(f"Motor connection failed: {e}")
                
                # Train reconnection
                if not self.train_connected:
                    logging.info("Retrying train connection...")
                    try:
                        train_config = self.config.get('train', {})
                        channel = train_config.get('channel', 'can0')
                        motor_id = train_config.get('motor_id', 104)
                        tick = train_config.get('tick', 0.0025)
                        
                        stop_worker(self.train_worker)  # 이전 워커가 남아 있으면 먼저 정리
                        self.train_worker = TrainWorker(channel, motor_id, tick, train_config=train_config, recording=self.config.get('recording'))
                        self.train_worker.start()
                        wait_status(self.train_worker, 2.0)  # 첫 상태 수신까지 최대 2초 대기 (고정 대기 시 중복 워커 생성 방지)
                        
                        if self.train_worker.get_status():
                            self.train_connected = True
                            logging.info(f"Train connected on {channel}")
                    except Exception as e:
                        logging.error(f"Train connection failed: {e}")
                
                # Arduino reconnection
                if not self.arduino_connected:
                    logging.info("Retrying Arduino connection...")
                    try:
                        arduino_config = self.config.get('arduino', {})
                        port = arduino_config.get('port', '/dev/ttyARDUINO')
                        baudrate = arduino_config.get('baudrate', 115200)
                        tick = arduino_config.get('tick', 0.01)
                        
                        stop_worker(self.arduino_worker)  # 이전 워커가 남아 있으면 먼저 정리
                        self.arduino_worker = ArduinoWorker(port=port, baudrate=baudrate, tick=tick)
                        if self.arduino_worker.connect():
                            self.arduino_worker.start()
                            self.arduino_connected = True
                            logging.info(f"Arduino connected on {port}")
                    except Exception as e:
                        logging.error(f"Arduino connection failed: {e}")
            
            def run(self):
                """Run headless worker"""
                self.connect_all()
                logging.info("Headless mode running. Press Ctrl+C to exit.")
                
                self.last_blink_time = time.time()
                last_retry_time = time.time()
                
                try:
                    while True:
                        current_time = time.time()
                        
                        # Retry connections every 5 seconds
                        if current_time - last_retry_time >= 5.0:
                            self.retry_connections()
                            last_retry_time = current_time
                            
                            # Check for auto homing trigger (after retry connections)
                            if self.auto_homing_enabled and not self.auto_homing_triggered:
                                if self.motor_connected and self.train_connected and self.motor_worker:
                                    motor_st = self.motor_worker.get_status()
                                    if motor_st and motor_st.get('run', False):
                                        self.auto_homing_triggered = True
                                        self.homing_trigger_time = time.time()
                                        logging.info("AUTO HOMING: Starting homing sequence...")
                                        
                                        # Start motor homing (wave가 돌고 있으면 먼저 정지)
                                        self.motor_worker.send_command({'type': 'wave_stop'})
                                        self.motor_worker.send_command({'type': 'homing'})
                                        
                                        # Start train homing
                                        if self.train_worker:
                                            train_config = self.config.get('train', {})
                                            homing_config = train_config.get('homing', {})
                                            self.train_worker.send_command({
                                                'type': 'start_homing',
                                                'fast_velocity': homing_config.get('fast_velocity', -1000),
                                                'slow_velocity': homing_config.get('slow_velocity', -100),
                                                'current_threshold': homing_config.get('current_threshold', 1.0)
                                            })
                        
                        # Update motor run status to Arduino worker
                        if self.motor_connected and self.motor_worker and self.arduino_worker:
                            motor_st = self.motor_worker.get_status()
                            if motor_st:
                                motor_running = motor_st.get('run', False)
                                self.arduino_worker.update_motor_run_status(motor_running)
                                
                                # Track motor RUN state changes - stop train and exit if RUN goes false
                                if self.last_motor_run_state is not None and self.last_motor_run_state == True and motor_running == False:
                                    logging.warning("MOTOR RUN DEACTIVATED: Stopping train and exiting program...")
                                    # Stop train
                                    if self.train_worker:
                                        self.train_worker.send_command({'type': 'stop_profile'})
                                        self.train_worker.send_command({'type': 'wave_stop'})
                                        logging.info("Train stopped")
                                    # Cleanup workers
                                    if self.motor_worker:
                                        self.motor_worker.stop()
                                    if self.train_worker:
                                        self.train_worker.stop()
                                    if self.arduino_worker:
                                        self.arduino_worker.stop()
                                    # Exit program
                                    logging.info("Program exiting...")
                                    sys.exit(0)
                                
                                self.last_motor_run_state = motor_running
                        
                        # Process Arduino switches and send to train worker
                        if self.arduino_connected and self.arduino_worker:
                            arduino_st = self.arduino_worker.get_status()
                            if arduino_st and "switch_states" in arduino_st:
                                switch_val = arduino_st['switch_states']
                                # Send switch status to train worker
                                if self.train_connected and self.train_worker:
                                    self.train_worker.send_command({
                                        'type': 'update_switch_status',
                                        'switch_status': switch_val
                                    })
                                
                                # Bit2 processing
                                # - OFF 전환: wave/profile 정지
                                # - ON 상태 유지 중: 홈잉이 끝났고 아직 시작 안 했으면 시작 (레벨 기준)
                                #   (bit2가 이미 ON인 채로 서비스가 시작돼도 홈잉 후 정상 시작되도록)
                                bit2 = (switch_val >> 2) & 0x01
                                if bit2 != self.last_bit2_state:
                                    self.last_bit2_state = bit2
                                    if bit2 == 0:
                                        # Bit2 OFF: Stop motor wave and train profile
                                        logging.info("BIT2 OFF: Stopping motor wave and train profile...")
                                        self.sequence_running = False

                                        if self.motor_worker:
                                            self.motor_worker.send_command({'type': 'wave_stop'})
                                            logging.info("BIT2: Motor wave stopped")

                                        if self.train_worker:
                                            self.train_worker.send_command({'type': 'stop_profile'})
                                            logging.info("BIT2: Train profile stopped")

                                if bit2 == 1 and not self.sequence_running:
                                    # Get motor and train homing status
                                    motor_running = False
                                    motor_homing_done = False
                                    train_homing_done = False

                                    if self.motor_worker:
                                        motor_st = self.motor_worker.get_status()
                                        if motor_st:
                                            motor_running = motor_st.get('run', False)
                                            motor_homing_done = motor_st.get('homing', False)

                                    if self.train_worker:
                                        train_st = self.train_worker.get_status()
                                        if train_st:
                                            phase = train_st.get('phase', '')
                                            train_homing_done = 'HOMING' not in phase

                                    # 홈잉 명령 후 최소 3초 경과 필요 (드라이브의 이전 세션 홈잉 완료 비트가 남아 있을 수 있음)
                                    homing_ready = (self.auto_homing_triggered and self.homing_trigger_time is not None
                                                    and time.time() - self.homing_trigger_time >= 3.0
                                                    and motor_homing_done and train_homing_done)

                                    # auto_homing_enabled=False: bit2 triggers homing
                                    if not self.auto_homing_enabled and not self.auto_homing_triggered:
                                        all_connected = (self.motor_connected and self.train_connected and self.arduino_connected)
                                        if all_connected and motor_running:
                                            self.auto_homing_triggered = True
                                            self.homing_trigger_time = time.time()
                                            logging.info("BIT2 HOMING: Starting homing sequence...")

                                            # Motor homing
                                            if self.motor_worker:
                                                self.motor_worker.send_command({'type': 'wave_stop'})
                                                self.motor_worker.send_command({'type': 'homing'})
                                                logging.info("BIT2 HOMING: Motor homing started")

                                            # Train homing
                                            if self.train_worker:
                                                train_config = self.config.get('train', {})
                                                homing_config = train_config.get('homing', {})
                                                self.train_worker.send_command({
                                                    'type': 'start_homing',
                                                    'fast_velocity': homing_config.get('fast_velocity', -1000),
                                                    'slow_velocity': homing_config.get('slow_velocity', -100),
                                                    'current_threshold': homing_config.get('current_threshold', 1.0)
                                                })
                                                logging.info("BIT2 HOMING: Train homing started")

                                    # Bit2 ON: Start motor wave and train profile if homing done
                                    elif motor_running and homing_ready:
                                        logging.info("BIT2 ON: Starting motor wave and train profile...")
                                        self.sequence_running = True

                                        # Start motor wave
                                        if self.motor_worker:
                                            motor_cfg = self.config.get('motor', {})
                                            wave_cfg = motor_cfg.get('wave', {})
                                            try:
                                                self.motor_worker.send_command({
                                                    'type': 'wave_start',
                                                    'amplitude': wave_cfg.get('amplitude', 7.5),
                                                    'frequency': wave_cfg.get('frequency', 0.5),
                                                    'vel': wave_cfg.get('velocity', 60),
                                                    'acc': wave_cfg.get('acceleration', 10000),
                                                    'start_angle': wave_cfg.get('start_angle'),
                                                    'approach_vel': wave_cfg.get('approach_velocity')
                                                })
                                                logging.info(f"BIT2: Motor wave started")
                                            except Exception as e:
                                                logging.error(f"BIT2: Motor wave start failed: {e}")

                                        # Start train profile
                                        if self.train_worker:
                                            train_cfg = self.config.get('train', {})
                                            profile_cfg = train_cfg.get('profile', {})
                                            try:
                                                self.train_worker.send_command({
                                                    'type': 'start_profile',
                                                    'velocity': profile_cfg.get('velocity', 4000),
                                                    'a_velocity': profile_cfg.get('a_velocity', 2000),
                                                    'accel': profile_cfg.get('acceleration', 10000),
                                                    'hold_time': profile_cfg.get('hold_time', 10.0),
                                                    'a_hold_time': profile_cfg.get('a_hold_time', 2.0),
                                                    'stop_time': 1.0,
                                                    'direction': 1
                                                })
                                                logging.info(f"BIT2: Train profile started")
                                            except Exception as e:
                                                logging.error(f"BIT2: Train profile start failed: {e}")
                                    elif time.time() - self.last_wait_log >= 10.0:
                                        self.last_wait_log = time.time()
                                        logging.warning(f"BIT2 ON: Waiting for homing to complete... "
                                                        f"(motor_run={motor_running}, motor_homing_done={motor_homing_done}, "
                                                        f"train_homing_done={train_homing_done}, homing_triggered={self.auto_homing_triggered})")
                        
                        # Update LED state
                        self.update_led_state()
                        
                        time.sleep(0.05)  # 20Hz update rate
                        
                except KeyboardInterrupt:
                    logging.info("Shutting down...")
                    if self.motor_worker:
                        self.motor_worker.stop()
                    if self.train_worker:
                        self.train_worker.stop()
                    if self.arduino_worker:
                        self.arduino_worker.stop()
        
        worker = HeadlessWorker(auto_homing_enabled)
        worker.run()
    else:
        # GUI mode
        app = QtWidgets.QApplication(sys.argv)
        window = MainWindow(auto_homing_enabled=auto_homing_enabled)
        logging.info(f"GUI mode started (auto_homing={'enabled' if auto_homing_enabled else 'disabled'})")
        window.show()
        sys.exit(app.exec_())


if __name__ == "__main__":
    main()
