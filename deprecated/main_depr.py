import sys
import time
import logging
import pathlib
import math
from PyQt5 import QtWidgets, uic
from PyQt5.QtCore import QTimer

# 프로젝트 내부 모듈
from drivers.motor_driver import Driver, CNT2DEG, DEG2CNT
from src.motor_worker import MotorWorker
from src.train_worker import TrainWorker
from src.arduino_worker import ArduinoWorker


def resource_path(relative: str) -> pathlib.Path:
    """리소스 파일 경로 반환"""
    base = pathlib.Path(__file__).parent
    return base / relative


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        
        # .ui 파일 로드
        ui_path = resource_path("resources/mainwindow.ui")
        uic.loadUi(ui_path, self)
        
        # 내부 상태
        self.drv: Driver | None = None
        self.motor_worker: MotorWorker | None = None
        self.connected = False
        self.t0 = 0
        
        # Train 모터 상태
        self.train_worker: TrainWorker | None = None
        self.train_connected = False
        self.train_profile_running = False
        self.train_wave_running = False
        
        # Arduino 상태
        self.arduino_worker: ArduinoWorker | None = None
        self.arduino_connected = False
        
        # 반복 모드 상태
        self.repeat_running = False
        self.repeat_current_command = 'left'  # 'left' 또는 'right'
        self.repeat_waiting_complete = False
        self.last_pr_status_code = 0
        
        # Wave motion 상태
        self.wave_running = False
        
        # 로깅 설정
        self.setup_logging()
        
        # 버튼 연결
        self.pushButton_homing.clicked.connect(self.on_homing_clicked)
        self.pushButton_send_left.clicked.connect(self.on_send_left_clicked)
        self.pushButton_send_right.clicked.connect(self.on_send_right_clicked)
        self.pushButton_repeat.clicked.connect(self.on_repeat_clicked)
        self.pushButton_wave.clicked.connect(self.on_wave_clicked)
        self.pushButton_train_profile.clicked.connect(self.on_train_profile_clicked)
        self.pushButton_train_wave.clicked.connect(self.on_train_wave_clicked)
        self.pushButton_estop.clicked.connect(self.on_estop_clicked)
        
        # 버튼 초기 상태 설정
        self.pushButton_homing.setEnabled(False)
        self.pushButton_send_left.setEnabled(False)
        self.pushButton_send_right.setEnabled(False)
        self.pushButton_repeat.setEnabled(False)
        self.pushButton_wave.setEnabled(False)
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
        
        # 시작 시 자동으로 모든 장치 연결 시도
        self.auto_connect_all_devices()
    
    def setup_logging(self):
        """로깅 시스템 설정"""
        logging.basicConfig(
            level=logging.INFO,
            format='%(asctime)s - %(levelname)s - %(message)s',
            datefmt='%Y-%m-%d %H:%M:%S'
        )
    
    def auto_connect_all_devices(self):
        """시작 시 모든 장치에 자동 연결 시도"""
        logging.info("Attempting to auto-connect to all devices...")
        
        # Motor 연결 시도
        if not self.connected:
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
        if not self.connected:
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
    
    def auto_connect_motor(self):
        """Motor 자동 연결"""
        try:
            port = "/dev/ttyMOTOR"
            baudrate = 38400
            
            # 모터 워커 프로세스 시작
            self.start_motor_worker(port, baudrate)
            self.connected = True
            self.t0 = time.perf_counter()
            
            self.label_connect.setText("CONNECTED")
            self.label_connect.setStyleSheet("color: green; font-weight: bold;")
            self.pushButton_homing.setEnabled(True)
            self.pushButton_send_left.setEnabled(True)
            self.pushButton_send_right.setEnabled(True)
            self.pushButton_repeat.setEnabled(True)
            self.pushButton_wave.setEnabled(True)
            self.pushButton_estop.setEnabled(True)
            
            logging.info(f"Motor connected successfully on {port} at {baudrate} baud")
            
        except Exception as e:
            self.label_connect.setText("DISCONNECTED")
            self.label_connect.setStyleSheet("color: red; font-weight: bold;")
            logging.warning(f"Motor connection failed: {e}")
    
    def auto_connect_train(self):
        """Train 자동 연결"""
        try:
            channel = "can0"
            motor_id = 104
            
            self.train_worker = TrainWorker(channel=channel, motor_id=motor_id, tick=0.0025)
            self.train_worker.start()
            self.train_connected = True
            
            self.label_train_connect.setText("CONNECTED")
            self.label_train_connect.setStyleSheet("color: green; font-weight: bold;")
            self.pushButton_train_profile.setEnabled(True)
            self.pushButton_train_wave.setEnabled(True)
            
            logging.info(f"Train connected successfully on {channel}, motor_id={motor_id}")
            
        except Exception as e:
            self.label_train_connect.setText("DISCONNECTED")
            self.label_train_connect.setStyleSheet("color: red; font-weight: bold;")
            logging.warning(f"Train connection failed: {e}")
    
    def auto_connect_arduino(self):
        """Arduino 자동 연결"""
        try:
            port = "/dev/ttyARDUINO"
            baudrate = 115200
            
            self.arduino_worker = ArduinoWorker(port=port, baudrate=baudrate, tick=0.01)
            
            # 연결 시도
            if self.arduino_worker.connect():
                self.arduino_worker.start()
                self.arduino_connected = True
                
                self.label_arduino_connect.setText("CONNECTED")
                self.label_arduino_connect.setStyleSheet("color: green; font-weight: bold;")
                
                logging.info(f"Arduino connected successfully on {port}")
            else:
                self.arduino_worker = None
                raise Exception("Failed to connect to Arduino")
                
        except Exception as e:
            self.label_arduino_connect.setText("DISCONNECTED")
            self.label_arduino_connect.setStyleSheet("color: red; font-weight: bold;")
            logging.warning(f"Arduino connection failed: {e}")
            if self.arduino_worker:
                self.arduino_worker = None
    
    def start_motor_worker(self, port, baudrate):
        """모터 워커 프로세스 시작"""
        if self.motor_worker is None:
            self.motor_worker = MotorWorker(port, baudrate, tick=0.016)  # 60Hz
            self.motor_worker.start()
            logging.info("Motor worker process started (60Hz)")
        else:
            logging.warning("Motor worker already running")
    
    def stop_motor_worker(self):
        """모터 워커 프로세스 중지"""
        if self.motor_worker is not None:
            self.motor_worker.stop()
            self.motor_worker = None
            logging.info("Motor worker process stopped")
    
    
    def on_homing_clicked(self):
        """Homing 버튼 핸들러"""
        if self.connected and self.motor_worker:
            try:
                self.motor_worker.send_command({'type': 'homing'})
                logging.info("Homing command sent")
            except Exception as e:
                logging.error(f"Homing command failed: {e}")
                QtWidgets.QMessageBox.warning(self, "Error", f"Homing failed: {e}")
    
    def on_move_clicked(self):
        """Move 명령 버튼 핸들러"""
        if self.connected and self.motor_worker:
            try:
                # 입력값 읽기
                target_deg = float(self.lineEdit_target.text())
                vel = int(self.lineEdit_vel.text())
                acc_dec = int(self.lineEdit_acc.text())
                wait = int(self.lineEdit_wait.text())
                
                # Move 명령 전송
                with self.motor_worker.lock:
                    self.drv.move(target_deg, vel, acc_dec, wait)
                
                logging.info(f"Move command sent: target={target_deg}°, vel={vel}, acc={acc_dec}, wait={wait}ms")
                
            except ValueError:
                logging.error("Invalid input values for move command")
                QtWidgets.QMessageBox.warning(self, "Input Error", 
                    "Please enter valid numeric values for all parameters")
            except Exception as e:
                logging.error(f"Move command failed: {e}")
                QtWidgets.QMessageBox.warning(self, "Error", f"Move command failed: {e}")
    
    def on_send_left_clicked(self):
        """Command A 단독 실행 버튼 핸들러"""
        if not self.connected or not self.motor_worker:
            return
        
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
            
            logging.info(f"Command A sent: target={target_deg}°, vel={vel}, acc={acc_dec}, wait={wait}ms")
            
        except ValueError:
            logging.error("Invalid input values for Command A")
            QtWidgets.QMessageBox.warning(self, "Input Error", 
                "Please enter valid numeric values for Command A parameters")
        except Exception as e:
            logging.error(f"Command A failed: {e}")
            QtWidgets.QMessageBox.warning(self, "Error", f"Command A failed: {e}")
    
    def on_send_right_clicked(self):
        """Command B 단독 실행 버튼 핸들러"""
        if not self.connected or not self.motor_worker:
            return
        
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
            
            logging.info(f"Command B sent: target={target_deg}°, vel={vel}, acc={acc_dec}, wait={wait}ms")
            
        except ValueError:
            logging.error("Invalid input values for Command B")
            QtWidgets.QMessageBox.warning(self, "Input Error", 
                "Please enter valid numeric values for Command B parameters")
        except Exception as e:
            logging.error(f"Command B failed: {e}")
            QtWidgets.QMessageBox.warning(self, "Error", f"Command B failed: {e}")
    
    def on_repeat_clicked(self):
        """반복 버튼 핸들러"""
        if not self.connected or not self.motor_worker:
            return
        
        if not self.repeat_running:
            # 반복 시작 - 현재 위치에서 더 먼 쪽으로 먼저 이동
            self.repeat_running = True
            self.repeat_waiting_complete = False
            
            # 현재 위치와 목표 위치 확인
            try:
                current_pos = self.motor_worker.stat.get('qdeg', 0.0)
                
                target_left = float(self.lineEdit_target_left.text())
                target_right = float(self.lineEdit_target_right.text())
                
                dist_left = abs(current_pos - target_left)
                dist_right = abs(current_pos - target_right)
                
                # 더 먼 쪽으로 먼저 이동
                if dist_left >= dist_right:
                    self.repeat_current_command = 'left'
                    self.label_repeat_status.setText("Running - Sending Command A")
                    self.send_repeat_command('left')
                    logging.info(f"Repeat mode started: Starting with Command A (distance: {dist_left:.2f}°)")
                else:
                    self.repeat_current_command = 'right'
                    self.label_repeat_status.setText("Running - Sending Command B")
                    self.send_repeat_command('right')
                    logging.info(f"Repeat mode started: Starting with Command B (distance: {dist_right:.2f}°)")
                
                self.pushButton_repeat.setText("STOP REPEAT")
                self.pushButton_repeat.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                
            except Exception as e:
                logging.error(f"Failed to start repeat mode: {e}")
                self.repeat_running = False
                return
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
                cmd_name = "Command A"
            else:  # right
                target_deg = float(self.lineEdit_target_right.text())
                vel = int(self.lineEdit_vel_right.text())
                acc_dec = int(self.lineEdit_acc_right.text())
                wait = int(self.lineEdit_wait_right.text())
                cmd_name = "Command B"
            
            # Move 명령 전송
            self.motor_worker.send_command({
                'type': 'move',
                'target': target_deg,
                'vel': vel,
                'acc': acc_dec,
                'wait': wait
            })
            
            self.repeat_waiting_complete = True
            logging.info(f"Repeat: {cmd_name} sent - target={target_deg}°, vel={vel}, acc={acc_dec}, wait={wait}ms")
            
        except ValueError as e:
            logging.error(f"Invalid input values for {side} command: {e}")
            self.repeat_running = False
            self.pushButton_repeat.setText("START REPEAT")
            self.pushButton_repeat.setStyleSheet("background-color: green; color: white; font-weight: bold;")
            self.label_repeat_status.setText("Stopped - Input Error")
        except Exception as e:
            logging.error(f"Repeat command failed: {e}")
            self.repeat_running = False
            self.pushButton_repeat.setText("START REPEAT")
            self.pushButton_repeat.setStyleSheet("background-color: green; color: white; font-weight: bold;")
            self.label_repeat_status.setText("Stopped - Error")
    
    def on_wave_clicked(self):
        """Wave motion 버튼 핸들러"""
        if not self.connected or not self.motor_worker:
            return
        
        # wave_running 상태는 GUI에서 추적
        if not hasattr(self, 'wave_running'):
            self.wave_running = False
        
        if not self.wave_running:
            # Wave motion 시작
            try:
                # 현재 위치 확인
                current_pos = self.motor_worker.stat.get('qdeg', 0.0)
                
                # 0도 근접 체크 (±0.5도 이내)
                ZERO_TOLERANCE = 0.5  # degrees
                if abs(current_pos) > ZERO_TOLERANCE:
                    QtWidgets.QMessageBox.warning(
                        self, 
                        "Position Error", 
                        f"Cannot start wave motion.\n\n"
                        f"Current position: {current_pos:.2f}°\n"
                        f"Wave motion must start near 0° (within ±{ZERO_TOLERANCE}°)\n\n"
                        f"Please move to 0° before starting wave motion."
                    )
                    logging.warning(f"Wave motion blocked: current position {current_pos:.2f}° is not near 0°")
                    return
                
                # Worker에 wave start 명령 전송
                amplitude = float(self.lineEdit_wave_amplitude.text())
                frequency = float(self.lineEdit_wave_frequency.text())
                vel = int(self.lineEdit_wave_vel.text())
                acc = int(self.lineEdit_wave_acc.text())
                
                self.motor_worker.send_command({
                    'type': 'wave_start',
                    'amplitude': amplitude,
                    'frequency': frequency,
                    'vel': vel,
                    'acc': acc
                })
                
                self.wave_running = True
                self.pushButton_wave.setText("STOP WAVE")
                self.pushButton_wave.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                self.label_wave_status.setText(f"Running - {frequency}Hz, Amp:{amplitude}°")
                
                logging.info(f"Wave motion started from {current_pos:.2f}°: freq={frequency}Hz, amp={amplitude}°")
                
            except ValueError as e:
                logging.error(f"Invalid wave motion parameters: {e}")
                QtWidgets.QMessageBox.warning(self, "Input Error", 
                    "Please enter valid numeric values for wave parameters")
                return
        else:
            # Wave motion 중지
            self.motor_worker.send_command({'type': 'wave_stop'})
            self.wave_running = False
            self.pushButton_wave.setText("START WAVE")
            self.pushButton_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
            self.label_wave_status.setText("Stopped")
            logging.info("Wave motion stopped")
    
    
    def on_train_profile_clicked(self):
        """Train profile 버튼 핸들러"""
        if not self.train_connected or not self.train_worker:
            return
        
        if not self.train_profile_running:
            try:
                velocity = int(self.lineEdit_train_velocity.text())
                accel = int(self.lineEdit_train_accel.text())
                hold_time = float(self.lineEdit_train_hold.text())
                
                self.train_worker.send_command({
                    'type': 'start_profile',
                    'velocity': velocity,
                    'accel': accel,
                    'hold_time': hold_time,
                    'stop_time': 1.0,
                    'direction': 1
                })
                
                self.train_profile_running = True
                self.pushButton_train_profile.setText("STOP PROFILE")
                self.pushButton_train_profile.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                
                logging.info(f"Train profile started: v={velocity}, accel={accel}, hold={hold_time}s")
                
            except ValueError as e:
                logging.error(f"Invalid train profile parameters: {e}")
                QtWidgets.QMessageBox.warning(self, "Input Error", 
                    "Please enter valid numeric values for train profile parameters")
        else:
            # Profile 중지
            self.train_worker.send_command({'type': 'stop_profile'})
            self.train_profile_running = False
            self.pushButton_train_profile.setText("START PROFILE")
            self.pushButton_train_profile.setStyleSheet("background-color: green; color: white; font-weight: bold;")
            logging.info("Train profile stopped")
    
    def on_train_wave_clicked(self):
        """Train wave motion 버튼 핸들러"""
        if not self.train_connected or not self.train_worker:
            return
        
        if not self.train_wave_running:
            try:
                amplitude = int(self.lineEdit_train_wave_amp.text())
                frequency = float(self.lineEdit_train_wave_freq.text())
                
                self.train_worker.send_command({
                    'type': 'wave_start',
                    'amplitude': amplitude,
                    'frequency': frequency
                })
                
                self.train_wave_running = True
                self.pushButton_train_wave.setText("STOP WAVE")
                self.pushButton_train_wave.setStyleSheet("background-color: red; color: white; font-weight: bold;")
                
                logging.info(f"Train wave motion started: {frequency}Hz, {amplitude} ERPM")
                
            except ValueError as e:
                logging.error(f"Invalid train wave parameters: {e}")
                QtWidgets.QMessageBox.warning(self, "Input Error", 
                    "Please enter valid numeric values for train wave parameters")
        else:
            # Wave 중지
            self.train_worker.send_command({'type': 'wave_stop'})
            self.train_wave_running = False
            self.pushButton_train_wave.setText("START WAVE")
            self.pushButton_train_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
            logging.info("Train wave motion stopped")
    
    def on_estop_clicked(self):
        """E-STOP 버튼 핸들러"""
        if self.connected and self.motor_worker:
            try:
                # 반복 모드 중지
                if self.repeat_running:
                    self.repeat_running = False
                    self.repeat_waiting_complete = False
                    self.pushButton_repeat.setText("START REPEAT")
                    self.pushButton_repeat.setStyleSheet("background-color: green; color: white; font-weight: bold;")
                    self.label_repeat_status.setText("Stopped by E-STOP")
                
                # Wave motion 중지
                if hasattr(self, 'wave_running') and self.wave_running:
                    self.motor_worker.send_command({'type': 'wave_stop'})
                    self.wave_running = False
                    self.pushButton_wave.setText("START WAVE")
                    self.pushButton_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
                    self.label_wave_status.setText("Stopped by E-STOP")
                
                self.motor_worker.send_command({'type': 'estop'})
                logging.warning("E-STOP command sent!")
            except Exception as e:
                logging.error(f"E-STOP command failed: {e}")
        
        # Train 모터도 중지
        if self.train_connected and self.train_worker:
            try:
                if self.train_profile_running:
                    self.train_worker.send_command({'type': 'stop_profile'})
                    self.train_profile_running = False
                    self.pushButton_train_profile.setText("START PROFILE")
                    self.pushButton_train_profile.setStyleSheet("background-color: green; color: white; font-weight: bold;")
                
                if self.train_wave_running:
                    self.train_worker.send_command({'type': 'wave_stop'})
                    self.train_wave_running = False
                    self.pushButton_train_wave.setText("START WAVE")
                    self.pushButton_train_wave.setStyleSheet("background-color: blue; color: white; font-weight: bold;")
                
                logging.warning("Train E-STOP command sent!")
            except Exception as e:
                logging.error(f"Train E-STOP command failed: {e}")
    
    def on_tick(self):
        """60Hz 타이머 콜백 - 모터 상태 업데이트"""
        # Motor 상태 업데이트
        if self.connected and self.motor_worker:
            try:
                # 워커 프로세스에서 업데이트된 상태 읽기
                st = self.motor_worker.get_status()
                
                if st:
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
                    
                    # PR 상태 업데이트
                    if "pr_status_text" in st:
                        pr_code = st.get("pr_status_code", 0)
                        pr_text = st["pr_status_text"]
                        self.label_pr_status.setText(f"0x{pr_code:04X}: {pr_text}")
                        
                        # 반복 모드 로직: positioning completed (0x000X) 감지
                        if self.repeat_running and self.repeat_waiting_complete:
                            # PR 상태가 complete (0x0000~0x000F)인지 확인
                            if 0x0000 <= pr_code <= 0x000F:
                                # 이전 상태와 비교하여 새로운 complete 상태인지 확인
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
                                    
                                    logging.info(f"Repeat: Command completed, switching to next")
                        
                        # 현재 PR 상태 코드 저장
                        self.last_pr_status_code = pr_code
                    
            except Exception as e:
                logging.error(f"Status update error: {e}")
        
        # Train 상태 업데이트
        if self.train_connected and self.train_worker:
            try:
                train_st = self.train_worker.get_status()
                
                if train_st:
                    # 위치 정보 업데이트
                    if "pos_integrated" in train_st:
                        self.label_train_pos.setText(f"{train_st['pos_integrated']:+8.2f}")
                    
                    # 속도 정보 업데이트
                    if "velocity" in train_st:
                        self.label_train_vel.setText(f"{train_st['velocity']:+8.0f}")
                    
                    # 전류 정보 업데이트
                    if "current" in train_st:
                        self.label_train_cur.setText(f"{train_st['current']:5.2f}")
                    
                    # Phase 정보 업데이트
                    if "phase" in train_st:
                        self.label_train_phase.setText(train_st['phase'])
                    
            except Exception as e:
                logging.error(f"Train status update error: {e}")
        
        # Arduino 상태 업데이트
        if self.arduino_connected and self.arduino_worker:
            try:
                arduino_st = self.arduino_worker.get_status()
                
                if arduino_st:
                    # Switch States 업데이트
                    if "switch_states" in arduino_st:
                        switch_val = arduino_st['switch_states']
                        
                        # 비트 0 (첫번째 비트) 추출 및 표시
                        bit0 = switch_val & 0x01  # 마스크로 첫번째 비트 추출
                        self.label_arduino_bit0.setText(str(bit0))
                        if bit0 == 1:
                            self.label_arduino_bit0.setStyleSheet("font-size: 18pt; font-weight: bold; color: green;")
                        else:
                            self.label_arduino_bit0.setStyleSheet("font-size: 18pt; font-weight: bold; color: red;")
                        
                        # 비트 1 (두번째 비트) 추출 및 표시
                        bit1 = (switch_val >> 1) & 0x01  # 오른쪽으로 1비트 시프트 후 마스크
                        self.label_arduino_bit1.setText(str(bit1))
                        if bit1 == 1:
                            self.label_arduino_bit1.setStyleSheet("font-size: 18pt; font-weight: bold; color: green;")
                        else:
                            self.label_arduino_bit1.setStyleSheet("font-size: 18pt; font-weight: bold; color: red;")
                        
                        # Train worker에 switch status 전달
                        if self.train_connected and self.train_worker:
                            self.train_worker.send_command({
                                'type': 'update_switch_status',
                                'switch_status': switch_val
                            })
                    
            except Exception as e:
                logging.error(f"Arduino status update error: {e}")
    
    def closeEvent(self, event):
        """애플리케이션 종료 시 정리"""
        logging.info("Application closing...")
        
        # 재시도 타이머 중지
        if hasattr(self, 'retry_timer'):
            self.retry_timer.stop()
        
        if self.connected:
            self.stop_motor_worker()
        
        if self.train_connected and self.train_worker:
            self.train_worker.stop()
        
        if self.arduino_connected and self.arduino_worker:
            self.arduino_worker.stop()
        
        event.accept()
        logging.info("Application closed")


def main():
    """메인 진입점"""
    app = QtWidgets.QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
