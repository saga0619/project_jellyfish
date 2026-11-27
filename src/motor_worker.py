import multiprocessing as mp
import time
import logging
import math


# 마지막 정상 poll 이후 이 시간이 지나면 연결 끊김으로 보고 재연결 시도
DISCONNECT_TIMEOUT = 3.0   # s
RECONNECT_INTERVAL = 2.0   # s
ERROR_LOG_INTERVAL = 5.0   # s, 통신 에러 로그 최소 간격 (로그 폭주 방지)


APPROACH_TOLERANCE = 0.5   # deg, 시작 각도 도착 판정 오차
APPROACH_SETTLE = 0.3      # s, 도착 후 안정 대기
DEFAULT_APPROACH_VEL = 30  # rpm (모터축), 시작 각도로 이동할 때 속도


def wave_phase_for_position(qdeg, amplitude):
    """
    현재 위치에서 wave가 이어지도록 시작 위상(rad)을 계산
    궤적: amplitude * (1 - cos(theta)), theta in [0, pi] (상승 구간)
    """
    if qdeg is None or amplitude <= 0:
        return 0.0
    ratio = 1.0 - qdeg / amplitude
    ratio = max(-1.0, min(1.0, ratio))
    return math.acos(ratio)


def motor_worker_process(port, baudrate, cmd_queue, status_queue, tick=0.016, recording=None):
    """
    모터 제어 프로세스
    - 별도의 프로세스에서 실행되어 GIL 영향 없음
    - cmd_queue로 명령 수신
    - status_queue로 상태 전송
    - 통신이 끊기면 자동으로 재연결 시도 (status['connected']로 보고)
    """
    # 프로세스 내부에서 driver 생성
    from drivers.motor_driver import Driver

    try:
        drv = Driver(port=port, baudrate=baudrate)
        drv.connect()
        logging.info(f"MotorWorker process connected on {port}")
        from src.recorder import CsvRecorder
        rec = CsvRecorder('wing', [
            't', 'qdeg', 'qdot_cnt_s', 'torque', 'q_cnt', 'ready', 'run', 'error', 'homing',
            'pr_status', 'wave_target_deg', 'connected'], recording)
    except Exception as e:
        logging.error(f"MotorWorker process connection failed: {e}")
        return

    # Wave motion 상태
    wave_running = False
    wave_start_time = 0.0
    wave_phase0 = 0.0       # 시작 위상 (현재 위치에서 이어서 시작)
    wave_last_update = 0.0  # 마지막 wave 명령 전송 시간
    wave_amplitude = 1.0
    wave_frequency = 0.5
    wave_vel = 60
    wave_acc = 10000
    wave_target = None      # 마지막으로 보낸 wave 목표 각도 (기록용)

    # 시작 각도 이동(approach) 상태: 지정한 시작 각도로 먼저 이동한 뒤 wave 시작
    approaching = False
    approach_target = 0.0
    approach_deadline = 0.0
    approach_sent = False
    approach_arrived_at = None
    approach_vel = DEFAULT_APPROACH_VEL

    # 연결 상태
    connected = True
    last_ok = time.perf_counter()
    last_reconnect_try = 0.0
    error_count = 0          # 마지막 정상 poll 이후 에러 수
    last_error_log = 0.0
    last_stat = {}

    def align_wave(now):
        """현재 위치 기준으로 wave 시작 시각/위상 재설정"""
        nonlocal wave_start_time, wave_phase0, wave_last_update
        qdeg = last_stat.get('qdeg')
        wave_phase0 = wave_phase_for_position(qdeg, wave_amplitude)
        wave_start_time = now
        wave_last_update = 0.0  # 즉시 첫 명령 전송
        start_deg = wave_amplitude * (1 - math.cos(wave_phase0))
        logging.info(f"Wave aligned to current position: qdeg={qdeg}, start={start_deg:.2f}°")

    t0 = time.perf_counter()
    logging.info(f"MotorWorker process started with tick={tick:.4f}s (~{1/tick:.1f}Hz)")

    try:
        while True:
            now = time.perf_counter()
            now_rel = now - t0

            # 명령 처리 (non-blocking)
            while not cmd_queue.empty():
                try:
                    cmd = cmd_queue.get_nowait()
                    cmd_type = cmd.get('type')

                    if cmd_type == 'stop':
                        logging.info("MotorWorker process received stop command")
                        return

                    elif cmd_type == 'move':
                        drv.move(cmd['target'], cmd['vel'], cmd['acc'], cmd['wait'])

                    elif cmd_type == 'homing':
                        drv.homing()

                    elif cmd_type == 'estop':
                        drv.estop()

                    elif cmd_type == 'wave_start':
                        wave_amplitude = cmd['amplitude']
                        wave_frequency = cmd['frequency']
                        wave_vel = cmd['vel']
                        wave_acc = cmd['acc']
                        start_angle = cmd.get('start_angle')
                        if start_angle is None:
                            # 시작 각도 미지정: 정지했던 위치에서 이어서 시작 (0°로 급이동 방지)
                            approaching = False
                            wave_running = True
                            align_wave(time.perf_counter())
                            logging.info(f"Wave motion started: {wave_frequency}Hz, {wave_amplitude}°")
                        else:
                            # 시작 각도 지정: wave 궤적 범위(0 ~ 2*amplitude) 안으로 제한
                            lo, hi = 0.0, 2.0 * wave_amplitude
                            target = min(hi, max(lo, float(start_angle)))
                            if target != float(start_angle):
                                logging.warning(f"Wave start_angle {start_angle}° out of range [{lo}, {hi}], using {target}°")
                            wave_running = False
                            approaching = True
                            approach_target = target
                            approach_vel = int(cmd.get('approach_vel') or DEFAULT_APPROACH_VEL)
                            approach_sent = False
                            approach_arrived_at = None
                            # 타임아웃: 거리 / 속도 기준 3배 + 10초 (velocity 단위 = 모터축 rpm)
                            dist = abs(target - last_stat.get('qdeg', target))
                            deg_per_s = approach_vel * 6.0 / 70.0
                            approach_deadline = time.perf_counter() + 3.0 * dist / max(deg_per_s, 0.1) + 10.0
                            logging.info(f"Wave approach: moving to start angle {target:.2f}° "
                                         f"(from {last_stat.get('qdeg')}, vel={approach_vel})")

                    elif cmd_type == 'wave_stop':
                        wave_running = False
                        if approaching:
                            logging.info("Wave approach cancelled")
                        approaching = False
                        logging.info("Wave motion stopped")

                except Exception as e:
                    logging.error(f"Command processing error: {e}")

            # 연결 끊김 상태: 주기적으로 재연결 시도
            if not connected:
                if now - last_reconnect_try >= RECONNECT_INTERVAL:
                    last_reconnect_try = now
                    try:
                        try:
                            drv.client.close()
                        except Exception:
                            pass
                        if drv.client.connect():
                            st = drv.poll()
                            last_stat = dict(st)
                            connected = True
                            last_ok = time.perf_counter()
                            logging.info(f"MotorWorker reconnected on {port} (after {error_count} errors)")
                            error_count = 0
                            if wave_running:
                                align_wave(time.perf_counter())
                            if approaching:
                                approach_sent = False  # 시작 각도 이동 명령 다시 전송
                    except Exception as e:
                        logging.warning(f"MotorWorker reconnect failed: {e}")

            # 모터 상태 폴링
            if connected:
                try:
                    st = drv.poll()
                    last_stat = dict(st)
                    last_ok = time.perf_counter()
                    error_count = 0
                    # CSV 기록 (poll 성공할 때마다)
                    rec.write((f"{time.time():.4f}", f"{st.get('qdeg', 0):.4f}", st.get('qdot'),
                               st.get('torque'), st.get('q'), int(st.get('ready', False)),
                               int(st.get('run', False)), int(st.get('error', False)),
                               int(st.get('homing', False)), st.get('pr_status_code'),
                               f"{wave_target:.4f}" if (wave_running and wave_target is not None) else "",
                               1))
                except Exception as e:
                    error_count += 1
                    if now - last_error_log >= ERROR_LOG_INTERVAL:
                        logging.error(f"MotorWorker poll error ({error_count} since last OK): {e}")
                        last_error_log = now
                    if time.perf_counter() - last_ok >= DISCONNECT_TIMEOUT:
                        connected = False
                        last_reconnect_try = 0.0  # 즉시 재연결 시도
                        logging.error(f"MotorWorker connection lost on {port}, reconnecting every {RECONNECT_INTERVAL}s")

            # 상태 전송 (끊김 중에도 마지막 상태 + connected=False 전송)
            # 주의: 'run' 값은 건드리지 않음 (main.py는 run이 False가 되면 프로그램을 종료함)
            # 한 번도 poll에 성공하지 못했으면 보내지 않음 (main.py가 빈 상태로 연결 실패를 판단함)
            if last_stat:
                status = dict(last_stat)
                status["time"] = now_rel
                status["connected"] = connected
                status["comm_errors"] = error_count
                status["wave_running"] = wave_running or approaching
                status["wave_approaching"] = approaching

                # status_queue가 가득 차지 않도록 이전 상태 제거
                while not status_queue.empty():
                    try:
                        status_queue.get_nowait()
                    except:
                        break
                status_queue.put(status)

            # 시작 각도로 이동 → 도착하면 그 각도에서 wave 시작
            if approaching and connected:
                try:
                    current_time = time.perf_counter()
                    if not approach_sent:
                        drv.move(approach_target, approach_vel, wave_acc, 0)
                        wave_target = approach_target
                        approach_sent = True
                    qdeg = last_stat.get('qdeg')
                    if qdeg is not None and abs(qdeg - approach_target) <= APPROACH_TOLERANCE:
                        if approach_arrived_at is None:
                            approach_arrived_at = current_time
                        elif current_time - approach_arrived_at >= APPROACH_SETTLE:
                            approaching = False
                            wave_running = True
                            # 궤적 위상을 시작 각도에 맞춤 (상승 구간에서 출발)
                            wave_phase0 = wave_phase_for_position(approach_target, wave_amplitude)
                            wave_start_time = current_time
                            wave_last_update = 0.0
                            logging.info(f"Wave motion started at {approach_target:.2f}° (qdeg={qdeg:.2f}): "
                                         f"{wave_frequency}Hz, {wave_amplitude}°")
                    else:
                        approach_arrived_at = None
                    if approaching and current_time >= approach_deadline:
                        # 도착 못 함: 현재 위치에서 이어서 wave 시작
                        approaching = False
                        wave_running = True
                        align_wave(current_time)
                        logging.error(f"Wave approach timeout: target={approach_target:.2f}°, qdeg={qdeg}. "
                                      f"Starting wave from current position")
                except Exception as e:
                    if now - last_error_log >= ERROR_LOG_INTERVAL:
                        logging.error(f"Wave approach error: {e}")
                        last_error_log = now
                    approach_sent = False  # 재연결 후 다시 이동 명령

            # Wave motion 처리 (20Hz로 제한하여 poll() 속도 유지)
            if wave_running and connected:
                try:
                    current_time = time.perf_counter()
                    # 40ms마다만 wave 명령 전송
                    if current_time - wave_last_update >= 0.04:
                        elapsed_time = current_time - wave_start_time
                        theta = wave_phase0 + 2 * math.pi * wave_frequency * elapsed_time
                        target_pos = wave_amplitude * (1 - math.cos(theta))
                        drv.move(target_pos, wave_vel, wave_acc, 0)
                        wave_target = target_pos
                        wave_last_update = current_time
                except Exception as e:
                    # 통신 에러는 위 poll 로직이 재연결 처리 → wave는 유지 (재연결 시 위치 재정렬)
                    if now - last_error_log >= ERROR_LOG_INTERVAL:
                        logging.error(f"Wave motion error: {e}")
                        last_error_log = now

            # 다음 틱까지 대기
            time.sleep(tick)

    finally:
        try:
            drv.client.close()
        except:
            pass
        rec.close()
        logging.info("MotorWorker process stopped")


class MotorWorker:
    """
    모터 워커 프로세스 래퍼
    - multiprocessing으로 별도 프로세스에서 실행
    - Queue를 통한 명령/상태 통신
    """
    def __init__(self, port, baudrate, tick=0.016, recording=None):
        self.port = port
        self.baudrate = baudrate
        self.tick = tick
        self.recording = recording or {}

        # 프로세스 간 통신용 Queue
        self.cmd_queue = mp.Queue()
        self.status_queue = mp.Queue()

        self.process = None
        self.stat = {}

    def start(self):
        """워커 프로세스 시작"""
        self.process = mp.Process(
            target=motor_worker_process,
            args=(self.port, self.baudrate, self.cmd_queue, self.status_queue, self.tick, self.recording),
            daemon=True
        )
        self.process.start()
        logging.info("MotorWorker process started")

    def stop(self):
        """워커 프로세스 중지"""
        if self.process and self.process.is_alive():
            self.cmd_queue.put({'type': 'stop'})
            self.process.join(timeout=1.0)
            if self.process.is_alive():
                self.process.terminate()
            logging.info("MotorWorker process stopped")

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
