import multiprocessing as mp
import math
import time
import logging


# 하단 끝 스위치(bit0) / 상단 끝 스위치(bit1)
BIT_LOW_END = 0x01
BIT_HIGH_END = 0x02

# 보호 기본값 (AK80-9 KV100, V2.1 보드: 정격 약 10.3A, 최대 약 22.3A)
DEFAULT_PROTECTION = {
    'sustained_current': 10.0,  # A, 이 값 이상이 sustained_time 동안 지속되면 정지
    'sustained_time': 1.5,      # s
    'instant_current': 18.0,    # A, 이 값 이상이면 즉시 정지
    'max_temperature': None,    # °C, None이면 온도 보호 비활성
    'auto_recover': True,       # 과전류 정지/하단 아님 → 하단 복귀 후 profile 재시작
    'max_recoveries': 3,        # 정상 편도 1회 완료 없이 연속 복구 허용 횟수
    'recover_delay': 2.0,       # s, 과전류 정지 후 하단 복귀 시작까지 대기
}

DEFAULT_HOMING = {
    'fast_velocity': -1000,
    'slow_velocity': -100,
    'current_threshold': 1.0,
    # FAST 단계 걸림 판정: 이 전류 이상이 stall_time 동안 지속되면 정지
    # (레일 중간 턱을 지날 때 ~5.3A 순간 튐이 있어 순간값으로 판단하면 안 됨)
    'fast_stall_current': 8.0,
    'fast_stall_time': 0.5,
}


def _load_protection(train_config):
    prot = dict(DEFAULT_PROTECTION)
    train_config = train_config or {}
    # 구버전 config 호환: train.max_current → sustained_current
    if 'max_current' in train_config:
        prot['sustained_current'] = train_config['max_current']
    prot.update({k: v for k, v in (train_config.get('protection') or {}).items() if k in prot})
    return prot


def train_worker_process(channel, motor_id, cmd_queue, status_queue, tick=0.0025, train_config=None, recording=None):
    """
    Train 모터 제어 프로세스 (400Hz)
    - CAN 기반 AK809 모터
    - cmd_queue로 명령 수신
    - status_queue로 상태 전송
    """
    from drivers.train_driver import AK809Motor

    prot = _load_protection(train_config)
    homing_cfg = dict(DEFAULT_HOMING)
    homing_cfg.update((train_config or {}).get('homing') or {})
    # 하강(direction<0) ACCEL1 전용 가속도 [ERPM/s, 실제 시간 기준]. None이면 기존(accel*0.3, 틱 기준)
    down_accel1 = ((train_config or {}).get('profile') or {}).get('down_accel1')
    # 하강 시작 토크 모드: 천장 정지 유지 전류에서 전류를 줄여 중력으로 자연스럽게 내려가게 하고,
    # 목표 속도(a_velocity)에 도달하면 속도 제어(A_HOLD)로 전환
    td = dict({'enabled': False, 'ramp_rate': 1.0, 'min_current': 0.0, 'timeout': 8.0, 'min_velocity': 150},
              **(((train_config or {}).get('profile') or {}).get('torque_descent') or {}))
    i_cmd = None            # 토크 모드 전류 명령 (기록용, 속도 모드면 None)
    td_i_start = 0.0
    td_moving = False       # 토크 하강 중 최저 속도 이상으로 움직이기 시작했는지
    stop_cur_sum = 0.0      # 천장 STOP 동안 유지 전류 평균 계산용
    stop_cur_n = 0

    try:
        motor = AK809Motor(channel=channel, motor_id=motor_id)
        logging.info(f"TrainWorker process connected to {channel}, motor_id={motor_id}")

        # 초기 상태 수신
        for _ in range(20):
            motor.recv_once(0.005)
        logging.info("Train motor status receiving started")
        logging.info(f"Train protection: {prot}")
        from src.recorder import CsvRecorder
        rec = CsvRecorder('train', [
            't', 'mode', 'v_cmd', 'vel_erpm', 'cur_a', 'temp_c', 'err',
            'pos_raw', 'pos_int_deg', 'dir', 'switch', 'recov', 'i_cmd'], recording)
    except Exception as e:
        logging.error(f"TrainWorker process connection failed: {e}")
        return

    # Homing 상태
    homing_running = False
    homing_phase = "FAST"  # FAST or SLOW
    homing_fast_velocity = homing_cfg['fast_velocity']  # ERPM
    homing_slow_velocity = homing_cfg['slow_velocity']  # ERPM
    homing_current_threshold = homing_cfg['current_threshold']  # A
    fast_over_since = None  # FAST 단계 걸림 전류 초과 시작 시각

    # 하단 복귀(자동 복구) 상태
    # homing 로직을 재사용하며, 완료되면 pending_profile로 profile을 시작한다
    returning = False          # True면 현재 homing은 하단 복귀용
    pending_profile = None     # 복귀 완료 후 시작할 profile 파라미터
    recover_wait_until = None  # 과전류 정지 후 복귀 시작 시각
    recovery_count = 0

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

    # 보호 상태
    over_since = None      # sustained_current 초과 시작 시각
    fault = None           # 온도 보호 등으로 정지된 경우 사유 (자동 복구 안 함)

    # 구간별 전류/속도 통계 (로그용)
    stat_mode = None
    stat_peak = 0.0
    stat_sum = 0.0
    stat_vel_peak = 0.0
    stat_vel_sum = 0.0
    stat_n = 0

    # 디버그용 주기적 상태 로그 (config train.debug_log: true일 때만, 움직이는 동안만)
    debug_log = bool((train_config or {}).get('debug_log', False))
    log_interval = (train_config or {}).get('debug_log_interval', 1.0)
    last_status_log = 0.0

    def low_end():
        return (switch_status & BIT_LOW_END) != 0

    def high_end():
        return (switch_status & BIT_HIGH_END) != 0

    def end_reached():
        """진행 방향의 끝 스위치가 눌렸는지"""
        return (direction < 0 and low_end()) or (direction > 0 and high_end())

    def begin_profile(params, t_now):
        nonlocal profile_running, v_target, v_a_target, accel, hold_time, a_hold_time
        nonlocal stop_time, direction, v_cmd, phase, t_phase_start
        v_target = params.get('velocity', 4000)
        v_a_target = params.get('a_velocity', 2000)
        accel = params.get('accel', 10000)
        hold_time = params.get('hold_time', 10.0)
        a_hold_time = params.get('a_hold_time', 2.0)
        stop_time = params.get('stop_time', 1.0)
        direction = params.get('direction', 1)
        profile_running = True
        v_cmd = 0.0
        phase = "ACCEL1"
        t_phase_start = t_now
        logging.info(f"Profile started: v_target={v_target}, v_a={v_a_target}, accel={accel}, direction={direction}")

    def begin_return(params, reason):
        """하단(bit0)으로 복귀 후 profile 시작"""
        nonlocal homing_running, homing_phase, returning, pending_profile
        # 하단에서 출발하므로 항상 위(+) 방향으로 시작
        pending_profile = dict(params, direction=1)
        returning = True
        homing_running = True
        homing_phase = "FAST"
        reset_fast_timer()
        logging.warning(f"Train returning to low end ({reason}), profile will restart after return")

    def reset_fast_timer():
        nonlocal fast_over_since
        fast_over_since = None

    def cancel_return():
        nonlocal returning, pending_profile, recover_wait_until
        returning = False
        pending_profile = None
        recover_wait_until = None

    last_profile_params = {}

    t0 = time.perf_counter()
    logging.info(f"TrainWorker process started with tick={tick:.4f}s (~{1/tick:.1f}Hz)")

    t_now = time.perf_counter()
    try:
        while True:
            t_prev, t_now = t_now, time.perf_counter()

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
                        homing_fast_velocity = cmd.get('fast_velocity', homing_cfg['fast_velocity'])
                        homing_slow_velocity = cmd.get('slow_velocity', homing_cfg['slow_velocity'])
                        homing_current_threshold = cmd.get('current_threshold', homing_cfg['current_threshold'])

                        # 프로파일과 wave, 복귀 중지
                        profile_running = False
                        wave_running = False
                        cancel_return()
                        fault = None

                        homing_running = True
                        homing_phase = "FAST"
                        fast_over_since = None
                        logging.info(f"Homing started: fast={homing_fast_velocity}, slow={homing_slow_velocity}, threshold={homing_current_threshold}A")

                    elif cmd_type == 'stop_homing':
                        homing_running = False
                        cancel_return()
                        motor.stop()
                        logging.info("Homing stopped")

                    elif cmd_type == 'start_profile':
                        params = {k: v for k, v in cmd.items() if k != 'type'}
                        last_profile_params = params
                        recovery_count = 0
                        fault = None
                        wave_running = False
                        cancel_return()

                        if low_end():
                            begin_profile(params, t_now)
                        elif prot['auto_recover']:
                            # 하단이 아니면 먼저 하단으로 복귀
                            profile_running = False
                            begin_return(params, "start requested but not at low end")
                        else:
                            logging.warning(f"Profile start rejected: low end switch (bit0) not set (switch_status={switch_status})")

                    elif cmd_type == 'stop_profile':
                        profile_running = False
                        if returning:
                            homing_running = False
                        cancel_return()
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
                        # 프로파일/복귀 중지
                        profile_running = False
                        if returning:
                            homing_running = False
                        cancel_return()
                        logging.info(f"Train wave motion started: {wave_frequency}Hz, {wave_amplitude} ERPM")

                    elif cmd_type == 'wave_stop':
                        wave_running = False
                        motor.stop()
                        logging.info("Train wave motion stopped")

                    elif cmd_type == 'update_switch_status':
                        switch_status = cmd.get('switch_status', 0)

                except Exception as e:
                    logging.error(f"Train command processing error: {e}")

            # 과전류 정지 후 대기 → 하단 복귀 시작
            if recover_wait_until is not None and t_now >= recover_wait_until:
                recover_wait_until = None
                begin_return(pending_profile or last_profile_params, f"recovery {recovery_count}/{prot['max_recoveries']}")

            # Homing 실행 (2단계) - 일반 homing과 하단 복귀 공용
            if homing_running:
                # 전류 체크
                pos_raw, pos_int, vel, cur, temp, err = motor.recv_once(0.0005)

                if homing_phase == "FAST":
                    # FAST 단계: 빠르게 이동
                    if low_end():
                        # Low end 스위치 감지 → SLOW 단계로 전환
                        homing_phase = "SLOW"
                        logging.info(f"Homing phase: FAST → SLOW (low end switch detected)")
                    else:
                        stall_i = homing_cfg['fast_stall_current']
                        if abs(cur) >= stall_i:
                            if fast_over_since is None:
                                fast_over_since = t_now
                        else:
                            fast_over_since = None
                        if fast_over_since is not None and t_now - fast_over_since >= homing_cfg['fast_stall_time']:
                            # 스위치 전에 높은 전류가 지속됨 (걸림/장애물)
                            fast_over_since = None
                            motor.stop()
                            homing_running = False
                            if returning:
                                logging.error(f"Return to low end aborted: Current={cur:.2f}A >= {stall_i}A "
                                              f"for {homing_cfg['fast_stall_time']}s before low end switch")
                                cancel_return()
                            else:
                                motor.reset_integrated_position()
                                logging.warning(f"Homing ended in FAST phase: Current={cur:.2f}A >= {stall_i}A "
                                                f"for {homing_cfg['fast_stall_time']}s before low end switch, Position reset to 0")
                        else:
                            motor.send_velocity_erpm(homing_fast_velocity)

                if homing_running and homing_phase == "SLOW":
                    # SLOW 단계: 천천히 이동하면서 전류로 감지
                    if abs(cur) >= homing_current_threshold:
                        # 전류가 임계값을 넘으면 정지하고 위치 리셋
                        motor.stop()
                        motor.reset_integrated_position()
                        homing_running = False
                        logging.info(f"Homing completed: Current={cur:.2f}A >= {homing_current_threshold}A, Position reset to 0")
                        if returning:
                            params = pending_profile
                            cancel_return()
                            begin_profile(params, t_now)
                    else:
                        motor.send_velocity_erpm(homing_slow_velocity)

            # Wave motion 실행 (20Hz 업데이트)
            elif wave_running:
                try:
                    # 20Hz로 제한
                    if t_now - wave_last_update >= 0.05:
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
                    if direction < 0 and down_accel1:
                        # 하강 가속: 저속 구간에서 걸림(stick-slip)이 생겨 빠르게 통과 (실제 경과 시간 기준)
                        v_cmd += down_accel1 * min(t_now - t_prev, 0.05)
                    else:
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
                    if end_reached():
                        phase = "DECEL2"
                        logging.info(f"Phase: HOLD → DECEL2 ({'low' if direction < 0 else 'high'} end reached)")
                    elif t_now - t_phase_start >= hold_time:
                        phase = "DECEL1"
                        logging.info("Phase: HOLD → DECEL1 (time expired)")

                elif phase == "DECEL1":
                    # Target V → A Target V
                    # Forced deceleration if switch triggered
                    if end_reached():
                        v_cmd -= 100000 * tick
                    else:
                        v_cmd -= accel * tick

                    if v_cmd <= v_a_target:
                        v_cmd = v_a_target
                        phase = "A_HOLD2"
                        t_phase_start = t_now
                        logging.info(f"Phase: DECEL1 → A_HOLD2 (v={v_a_target})")

                elif phase == "A_HOLD2":
                    # A Target V 유지
                    if end_reached():
                        phase = "DECEL2"
                        logging.info(f"Phase: A_HOLD2 → DECEL2 ({'low' if direction < 0 else 'high'} end reached)")
                    elif t_now - t_phase_start >= a_hold_time:
                        phase = "DECEL2"
                        logging.info("Phase: A_HOLD2 → DECEL2")

                elif phase == "DECEL2":
                    # A Target V → 0
                    # Forced deceleration if switch triggered
                    if end_reached():
                        v_cmd -= 100000 * tick
                    else:
                        v_cmd -= accel * 0.333 * tick

                    if v_cmd <= 0:
                        v_cmd = 0
                        phase = "STOP"
                        t_phase_start = t_now
                        motor.stop()
                        # 편도 1회 정상 완료 → 연속 복구 카운트 초기화
                        recovery_count = 0
                        logging.info("Phase: DECEL2 → STOP")

                elif phase == "STOP":
                    # 천장(위로 가던 중 정지)에서 버티는 전류 측정
                    if direction > 0:
                        stop_cur_sum += motor.current_a
                        stop_cur_n += 1
                    if t_now - t_phase_start >= stop_time:
                        v_cmd = 0
                        direction *= -1  # 방향 반전
                        if direction < 0 and td['enabled'] and stop_cur_n > 0:
                            # 하강 시작: 토크 모드
                            td_i_start = stop_cur_sum / stop_cur_n
                            i_cmd = td_i_start
                            td_moving = False
                            phase = "TORQUE_DOWN"
                            t_phase_start = t_now
                            logging.info(f"Phase: STOP → TORQUE_DOWN (hold current {td_i_start:.2f}A, "
                                         f"ramp {td['ramp_rate']}A/s to {td['min_current']}A)")
                        else:
                            phase = "ACCEL1"
                            logging.info(f"Phase: STOP → ACCEL1 (direction={direction})")
                        stop_cur_sum, stop_cur_n = 0.0, 0

                elif phase == "TORQUE_DOWN":
                    # 유지 전류에서 천천히 줄여 중력으로 하강 시작
                    elapsed = t_now - t_phase_start
                    i_cmd = max(td['min_current'], td_i_start - td['ramp_rate'] * elapsed)
                    speed_down = -motor.velocity_erpm  # 하강 속도 (양수)
                    v_min = td['min_velocity']
                    if not td_moving and speed_down >= v_min:
                        td_moving = True
                    if speed_down >= v_a_target:
                        # 목표 속도 도달 → 속도 제어로 전환
                        phase = "A_HOLD"
                        v_cmd = v_a_target
                        t_phase_start = t_now
                        i_cmd = None
                        logging.info(f"Phase: TORQUE_DOWN → A_HOLD after {elapsed:.2f}s (v={-speed_down:.0f})")
                    elif td_moving and speed_down < v_min:
                        # 최저 속도 감시: 움직이던 기차가 느려짐(걸림) → 즉시 속도 제어, 최저 속도 이상 명령
                        phase = "ACCEL1"
                        v_cmd = float(v_min)
                        i_cmd = None
                        logging.warning(f"Phase: TORQUE_DOWN → ACCEL1 (min velocity guard: v={-speed_down:.0f} "
                                        f"< {v_min} ERPM after {elapsed:.2f}s, holding >= {v_min})")
                    elif elapsed >= td['timeout'] or speed_down < -200:
                        # 내려가지 않거나 위로 움직임 → 기존 속도 가속으로 전환
                        phase = "ACCEL1"
                        v_cmd = max(0.0, float(speed_down))
                        i_cmd = None
                        logging.warning(f"Phase: TORQUE_DOWN → ACCEL1 fallback after {elapsed:.2f}s "
                                        f"(v={-speed_down:.0f}, i_cmd={max(td['min_current'], td_i_start - td['ramp_rate'] * elapsed):.2f}A)")

                # 명령 전송
                if phase == "TORQUE_DOWN":
                    motor.send_current_a(i_cmd)
                else:
                    i_cmd = None
                    motor.send_velocity_erpm(direction * v_cmd)

            # 상태 수신
            try:
                pos_raw, pos_int, vel, cur, temp, err = motor.recv_once(0.0005)

                if homing_running:
                    mode = f"RETURN_{homing_phase}" if returning else f"HOMING_{homing_phase}"
                elif recover_wait_until is not None:
                    mode = "RECOVER_WAIT"
                elif wave_running:
                    mode = "WAVE"
                elif profile_running:
                    mode = phase
                elif fault:
                    mode = "FAULT"
                else:
                    mode = "IDLE"

                cur_abs = abs(cur)

                vel_abs = abs(vel)

                # 구간별 통계 로그 (구간이 바뀔 때 직전 구간의 최대/평균 전류·실측 속도 출력)
                if mode != stat_mode:
                    if stat_mode is not None and stat_n > 0 and stat_mode not in ("IDLE", "FAULT"):
                        logging.info(f"Current [{stat_mode}]: peak={stat_peak:.2f}A, avg={stat_sum / stat_n:.2f}A, "
                                     f"vel peak={stat_vel_peak:.0f} avg={stat_vel_sum / stat_n:.0f} ERPM, temp={temp}°C")
                    stat_mode, stat_peak, stat_sum, stat_n = mode, 0.0, 0.0, 0
                    stat_vel_peak, stat_vel_sum = 0.0, 0.0
                stat_peak = max(stat_peak, cur_abs)
                stat_sum += cur_abs
                stat_vel_peak = max(stat_vel_peak, vel_abs)
                stat_vel_sum += vel_abs
                stat_n += 1

                # 디버그용 주기적 상태 로그 (움직이는 동안만)
                if (debug_log and log_interval and mode not in ("IDLE", "FAULT")
                        and t_now - last_status_log >= log_interval):
                    last_status_log = t_now
                    cmd_str = f" (cmd {direction * v_cmd:+.0f})" if profile_running else ""
                    logging.info(f"[DEBUG] Train [{mode}] vel={vel:+.0f} ERPM{cmd_str}, cur={cur:+.2f}A, "
                                 f"temp={temp}°C, pos={pos_int:+.1f}°, dir={direction:+d}, "
                                 f"sw=0b{switch_status:03b}, recov={recovery_count}")

                # 과전류/과온 보호
                # - 즉시 기준: 모든 동작에서 적용
                # - 지속 기준: profile/wave에서만 적용 (homing은 자체 전류 판정 사용)
                moving = profile_running or wave_running or homing_running
                trip_reason = None
                if moving and cur_abs >= prot['instant_current']:
                    trip_reason = f"instant over current {cur:.2f}A >= {prot['instant_current']}A"
                elif (profile_running or wave_running) and cur_abs >= prot['sustained_current']:
                    if over_since is None:
                        over_since = t_now
                    elif t_now - over_since >= prot['sustained_time']:
                        trip_reason = (f"sustained over current {cur:.2f}A >= {prot['sustained_current']}A "
                                       f"for {t_now - over_since:.2f}s")
                else:
                    over_since = None

                over_temp = (prot['max_temperature'] is not None and moving
                             and temp >= prot['max_temperature'])
                if over_temp:
                    trip_reason = f"over temperature {temp}°C >= {prot['max_temperature']}°C"

                if trip_reason:
                    logging.warning(f"Train motor {trip_reason} (mode={mode})")
                    was_profile = profile_running
                    profile_running = False
                    wave_running = False
                    homing_running = False
                    v_cmd = 0.0
                    phase = "STOP"
                    over_since = None
                    motor.stop()
                    cancel_return()

                    if over_temp:
                        fault = trip_reason
                        logging.error("Train stopped due to over temperature (no auto recovery)")
                    elif was_profile and prot['auto_recover'] and recovery_count < prot['max_recoveries']:
                        recovery_count += 1
                        pending_profile = last_profile_params
                        recover_wait_until = t_now + prot['recover_delay']
                        logging.info(f"Profile stopped due to over current, recovering in {prot['recover_delay']}s "
                                     f"({recovery_count}/{prot['max_recoveries']})")
                    else:
                        fault = trip_reason
                        if was_profile and prot['auto_recover']:
                            logging.error(f"Profile stopped: recovery limit reached ({prot['max_recoveries']}), staying stopped")
                        else:
                            logging.info("Train stopped due to over current")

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
                    # 하단 복귀/복구 대기 중에도 profile 세션은 진행 중으로 보고
                    # (상위에서 stop_profile을 보내 취소할 수 있도록)
                    'profile_running': profile_running or returning or recover_wait_until is not None,
                    'wave_running': wave_running,
                    'homing_running': homing_running and not returning,
                    'recovery_count': recovery_count,
                    'fault': fault,
                }

                # status_queue가 가득 차지 않도록 이전 상태 제거
                while not status_queue.empty():
                    try:
                        status_queue.get_nowait()
                    except:
                        break

                status_queue.put(status)

                # CSV 기록 (매 틱)
                rec.write((f"{time.time():.4f}", mode,
                           f"{direction * v_cmd:.1f}" if profile_running else "0",
                           vel, f"{cur:.2f}", temp, err, f"{pos_raw:.1f}", f"{pos_int:.2f}",
                           direction, switch_status, recovery_count,
                           f"{i_cmd:.3f}" if (profile_running and i_cmd is not None) else ""))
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
        rec.close()
        logging.info("TrainWorker process stopped")


class TrainWorker:
    """
    Train 워커 프로세스 래퍼
    - multiprocessing으로 별도 프로세스에서 실행
    - Queue를 통한 명령/상태 통신
    - train_config: config.yaml의 train 섹션 (protection, homing 값 사용)
    """
    def __init__(self, channel="can0", motor_id=104, tick=0.0025, train_config=None, recording=None):
        self.channel = channel
        self.motor_id = motor_id
        self.tick = tick
        self.train_config = train_config or {}
        self.recording = recording or {}

        # 프로세스 간 통신용 Queue
        self.cmd_queue = mp.Queue()
        self.status_queue = mp.Queue()

        self.process = None
        self.stat = {}

    def start(self):
        """워커 프로세스 시작"""
        self.process = mp.Process(
            target=train_worker_process,
            args=(self.channel, self.motor_id, self.cmd_queue, self.status_queue, self.tick, self.train_config, self.recording),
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
