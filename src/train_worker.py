import multiprocessing as mp
import time
import logging


def train_worker_process(channel, motor_id, cmd_queue, status_queue, tick=0.0025):
    """
    Train 모터 제어 프로세스 (400Hz)
    - CAN 기반 AK809 모터
    - cmd_queue로 명령 수신
    - status_queue로 상태 전송
    """
    from drivers.train_driver import AK809Motor
    
    try:
        motor = AK809Motor(channel=channel, motor_id=motor_id)
        logging.info(f"TrainWorker process connected to {channel}, motor_id={motor_id}")
        
        # 초기 상태 수신
        for _ in range(20):
            motor.recv_once(0.005)
        logging.info("Train motor status receiving started")
    except Exception as e:
        logging.error(f"TrainWorker process connection failed: {e}")
        return
    
    # Homing 상태
    homing_running = False
    homing_phase = "FAST"  # FAST or SLOW
    homing_fast_velocity = -1000  # ERPM
    homing_slow_velocity = -100  # ERPM
    homing_current_threshold = 1.0  # A
    
    # 속도 프로파일 상태
    profile_running = False
    v_target = 4000
    v_a_target = 2000  # A Target V
    accel = 10000
    hold_time = 10.0
    a_hold_time = 2.0  # A Target V 유지 시간
    stop_time = 1.0
    direction = 1
    
    v_cmd = 0.0
    phase = "STOP"
    t_phase_start = 0.0
    
    # Switch status from Arduino
    switch_status = 0
    
    # Wave motion 상태
    wave_running = False
    wave_start_time = 0.0
    wave_last_update = 0.0
    wave_amplitude = 2000  # ERPM
    wave_frequency = 0.0369
    
    t0 = time.perf_counter()
    logging.info(f"TrainWorker process started with tick={tick:.4f}s (~{1/tick:.1f}Hz)")
    
    try:
        while True:
            t_now = time.perf_counter()
            
            # 명령 처리 (non-blocking)
            while not cmd_queue.empty():
                try:
                    cmd = cmd_queue.get_nowait()
                    cmd_type = cmd.get('type')
                    
                    if cmd_type == 'stop_process':
                        logging.info("TrainWorker process received stop command")
                        motor.stop()
                        motor.close()
                        return
                    
                    elif cmd_type == 'start_homing':
                        # Homing 시작
                        homing_fast_velocity = cmd.get('fast_velocity', -1000)
                        homing_slow_velocity = cmd.get('slow_velocity', -100)
                        homing_current_threshold = cmd.get('current_threshold', 1.0)
                        
                        # 프로파일과 wave 중지
                        profile_running = False
                        wave_running = False
                        
                        homing_running = True
                        homing_phase = "FAST"
                        logging.info(f"Homing started: fast={homing_fast_velocity}, slow={homing_slow_velocity}, threshold={homing_current_threshold}A")
                    
                    elif cmd_type == 'stop_homing':
                        homing_running = False
                        motor.stop()
                        logging.info("Homing stopped")
                    
                    elif cmd_type == 'start_profile':
                        # (switch_status & 0x01) 체크 (시작 조건)
                        if (switch_status & 0x01) != 1:
                            logging.warning(f"Profile start rejected: switch_status & 0x01 = {switch_status & 0x01} (must be 1)")
                            continue
                        
                        v_target = cmd.get('velocity', 4000)
                        v_a_target = cmd.get('a_velocity', 2000)
                        accel = cmd.get('accel', 10000)
                        hold_time = cmd.get('hold_time', 10.0)
                        a_hold_time = cmd.get('a_hold_time', 2.0)
                        stop_time = cmd.get('stop_time', 1.0)
                        direction = cmd.get('direction', 1)
                        
                        profile_running = True
                        v_cmd = 0.0
                        phase = "ACCEL1"
                        t_phase_start = t_now
                        logging.info(f"Profile started: v_target={v_target}, v_a={v_a_target}, accel={accel}")
                    
                    elif cmd_type == 'stop_profile':
                        profile_running = False
                        v_cmd = 0.0
                        phase = "STOP"
                        motor.stop()
                        logging.info("Profile stopped")
                    
                    elif cmd_type == 'send_velocity':
                        # 직접 속도 명령
                        vel = cmd.get('velocity', 0)
                        motor.send_velocity_erpm(vel)
                    
                    elif cmd_type == 'wave_start':
                        wave_amplitude = cmd.get('amplitude', 2000)
                        wave_frequency = cmd.get('frequency', 0.5)
                        wave_start_time = t_now
                        wave_last_update = 0.0
                        wave_running = True
                        # 프로파일 중지
                        profile_running = False
                        logging.info(f"Train wave motion started: {wave_frequency}Hz, {wave_amplitude} ERPM")
                    
                    elif cmd_type == 'wave_stop':
                        wave_running = False
                        motor.stop()
                        logging.info("Train wave motion stopped")
                    
                    elif cmd_type == 'update_switch_status':
                        switch_status = cmd.get('switch_status', 0)
                        
                except Exception as e:
                    logging.error(f"Train command processing error: {e}")
            
            # Homing 실행 (2단계)
            if homing_running:
                # 전류 체크
                pos_raw, pos_int, vel, cur, temp, err = motor.recv_once(0.0005)
                
                if homing_phase == "FAST":
                    # FAST 단계: 빠르게 이동
                    if (switch_status & 0x01) == 1:
                        # Low end 스위치 감지 → SLOW 단계로 전환
                        homing_phase = "SLOW"
                        logging.info(f"Homing phase: FAST → SLOW (low end switch detected)")
                    else:
                        if abs(cur) >= 5.0:
                        # 전류가 임계값을 넘으면 정지하고 위치 리셋
                            motor.stop()
                            motor.reset_integrated_position()
                            homing_running = False
                        else:
                            motor.send_velocity_erpm(homing_fast_velocity)
                
                if homing_phase == "SLOW":
                    # SLOW 단계: 천천히 이동하면서 전류로 감지
                    if abs(cur) >= homing_current_threshold:
                        # 전류가 임계값을 넘으면 정지하고 위치 리셋
                        motor.stop()
                        motor.reset_integrated_position()
                        homing_running = False
                        logging.info(f"Homing completed: Current={cur:.2f}A >= {homing_current_threshold}A, Position reset to 0")
                    else:
                        motor.send_velocity_erpm(homing_slow_velocity)
            
            # Wave motion 실행 (20Hz 업데이트)
            elif wave_running:
                try:
                    # 20Hz로 제한
                    if t_now - wave_last_update >= 0.05:
                        import math
                        elapsed_time = t_now - wave_start_time
                        # 1-cos 궤적: amplitude * (1 - cos(2π * frequency * t))
                        target_vel = wave_amplitude * (1 - math.cos(2 * math.pi * wave_frequency * elapsed_time))
                        motor.send_velocity_erpm(int(target_vel))
                        wave_last_update = t_now
                except Exception as e:
                    logging.error(f"Train wave motion error: {e}")
                    wave_running = False
            
            # 속도 프로파일 실행
            elif profile_running:
                if phase == "ACCEL1":
                    # 0 → A Target V
                    v_cmd += accel * 0.3 * tick
                    if v_cmd >= v_a_target:
                        v_cmd = v_a_target
                        phase = "A_HOLD"
                        t_phase_start = t_now
                        logging.info(f"Phase: ACCEL1 → A_HOLD (v={v_a_target})")
                
                elif phase == "A_HOLD":
                    # A Target V 유지
                    if t_now - t_phase_start >= a_hold_time:
                        phase = "ACCEL2"
                        logging.info(f"Phase: A_HOLD → ACCEL2")
                
                elif phase == "ACCEL2":
                    # A Target V → Target V
                    v_cmd += accel * tick
                    if v_cmd >= v_target:
                        v_cmd = v_target
                        phase = "HOLD"
                        t_phase_start = t_now
                        logging.info(f"Phase: ACCEL2 → HOLD (v={v_target})")
                
                elif phase == "HOLD":
                    # Target V 유지
                    # Check switch status for early termination
                    if direction < 0 and (switch_status & 0x01) == 1:
                        phase = "DECEL2"
                        logging.info("Phase: HOLD → DECEL1 (low end reached)")
                    elif direction > 0 and (switch_status & 0x02) == 1:
                        phase = "DECEL2"
                        logging.info("Phase: HOLD → DECEL1 (high end reached)")
                    elif t_now - t_phase_start >= hold_time:
                        phase = "DECEL1"
                        logging.info("Phase: HOLD → DECEL1 (time expired)")
                
                elif phase == "DECEL1":
                    # Target V → A Target V
                    # Forced deceleration if switch triggered
                    if direction < 0 and (switch_status & 0x01) == 1:
                        v_cmd -= 100000 * tick
                    elif direction > 0 and (switch_status & 0x02) == 1:
                        v_cmd -= 100000 * tick
                    else:
                        v_cmd -= accel * tick
                    
                    if v_cmd <= v_a_target:
                        v_cmd = v_a_target
                        phase = "A_HOLD2"
                        t_phase_start = t_now
                        logging.info(f"Phase: DECEL1 → A_HOLD2 (v={v_a_target})")
                
                elif phase == "A_HOLD2":
                    if direction < 0 and (switch_status & 0x01) == 1:
                        phase = "DECEL2"
                        logging.info("Phase: A_HOLD2 → DECEL2 (low end reached)")
                    elif direction > 0 and (switch_status & 0x02) == 1:
                        phase = "DECEL2"
                        logging.info("Phase: A_HOLD2 → DECEL2 (high end reached)")
                    # A Target V 유지
                    if t_now - t_phase_start >= a_hold_time:
                        phase = "DECEL2"
                        logging.info("Phase: A_HOLD2 → DECEL2")
                
                elif phase == "DECEL2":
                    # A Target V → 0
                    # Forced deceleration if switch triggered
                    if direction < 0 and (switch_status & 0x01) == 1:
                        v_cmd -= 100000 * tick
                    elif direction > 0 and (switch_status & 0x02) == 1:
                        v_cmd -= 100000 * tick
                    else:
                        v_cmd -= accel * 0.333 * tick
                    
                    if v_cmd <= 0:
                        v_cmd = 0
                        phase = "STOP"
                        t_phase_start = t_now
                        motor.stop()
                        logging.info("Phase: DECEL2 → STOP")
                
                elif phase == "STOP":
                    if t_now - t_phase_start >= stop_time:
                        phase = "ACCEL1"
                        v_cmd = 0
                        direction *= -1  # 방향 반전
                        logging.info(f"Phase: STOP → ACCEL1 (direction={direction})")
                
                # 명령 전송
                motor.send_velocity_erpm(direction * v_cmd)
            
            # 상태 수신
            try:
                pos_raw, pos_int, vel, cur, temp, err = motor.recv_once(0.0005)
                
                if homing_running:
                    mode = f"HOMING_{homing_phase}"
                elif wave_running:
                    mode = "WAVE"
                elif profile_running:
                    mode = phase
                else:
                    mode = "IDLE"
                status = {
                    'pos_raw': pos_raw,
                    'pos_integrated': pos_int,
                    'velocity': vel,
                    'current': cur,
                    'temperature': temp,
                    'error': err,
                    'phase': mode,
                    'v_cmd': direction * v_cmd if profile_running else 0,
                    'time': t_now - t0,
                    'profile_running': profile_running,
                    'wave_running': wave_running,
                    'homing_running': homing_running,
                }

                # 과전류 보호 (homing 제외)
                if not homing_running and cur > 10.0:
                    logging.warning(f"Train motor over current: {cur}A")
                    if profile_running:
                        profile_running = False
                        v_cmd = 0.0
                        phase = "STOP"
                        motor.stop()
                        logging.info("Profile stopped due to over current")
                    elif wave_running:
                        wave_running = False
                        motor.stop()
                        logging.info("Wave motion stopped due to over current")

                
                # status_queue가 가득 차지 않도록 이전 상태 제거
                while not status_queue.empty():
                    try:
                        status_queue.get_nowait()
                    except:
                        break
                
                status_queue.put(status)
            except Exception as e:
                logging.error(f"TrainWorker status error: {e}")
            
            # 다음 틱까지 대기 (400Hz)
            time.sleep(tick)
            
    finally:
        try:
            motor.stop()
            motor.close()
        except:
            pass
        logging.info("TrainWorker process stopped")


class TrainWorker:
    """
    Train 워커 프로세스 래퍼
    - multiprocessing으로 별도 프로세스에서 실행
    - Queue를 통한 명령/상태 통신
    """
    def __init__(self, channel="can0", motor_id=104, tick=0.0025):
        self.channel = channel
        self.motor_id = motor_id
        self.tick = tick
        self.max_current = 10.0  # 최대 전류 제한 (Amps)
        
        # 프로세스 간 통신용 Queue
        self.cmd_queue = mp.Queue()
        self.status_queue = mp.Queue()
        
        self.process = None
        self.stat = {}
        
    def start(self):
        """워커 프로세스 시작"""
        self.process = mp.Process(
            target=train_worker_process,
            args=(self.channel, self.motor_id, self.cmd_queue, self.status_queue, self.tick),
            daemon=True
        )
        self.process.start()
        logging.info("TrainWorker process started (400Hz)")
    
    def stop(self):
        """워커 프로세스 중지"""
        if self.process and self.process.is_alive():
            self.cmd_queue.put({'type': 'stop_process'})
            self.process.join(timeout=1.0)
            if self.process.is_alive():
                self.process.terminate()
            logging.info("TrainWorker process stopped")
    
    def get_status(self):
        """최신 상태 가져오기 (non-blocking)"""
        while not self.status_queue.empty():
            try:
                self.stat = self.status_queue.get_nowait()
            except:
                break
        return self.stat.copy() if self.stat else {}
    
    def send_command(self, cmd):
        """명령 전송"""
        if self.process and self.process.is_alive():
            self.cmd_queue.put(cmd)
