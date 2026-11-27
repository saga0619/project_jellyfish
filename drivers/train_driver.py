#!/usr/bin/env python3
import can
import time
import struct

class AK809Motor:
    def __init__(self, channel="can0", motor_id=104, bitrate=1000000):
        self.motor_id = motor_id
        self.bus = can.interface.Bus(channel=channel, interface="socketcan", bitrate=bitrate)

        # 모터 상태 변수
        self.position_deg = 0.0         # 원래 CAN 위치 (포화됨)
        self.velocity_erpm = 0.0
        self.current_a = 0.0
        self.temperature_c = 0
        self.error = 0

        # 속도 적분 기반 위치 추정 변수
        self.integrated_position_deg = 0.0
        self.last_update_time = None

    # ------------------------------------------------------------------
    def send_velocity_erpm(self, velocity_erpm):
        vel_int = int(velocity_erpm)
        can_id = (3 << 8) | self.motor_id
        data = [
            (vel_int >> 24) & 0xFF, (vel_int >> 16) & 0xFF,
            (vel_int >> 8) & 0xFF, vel_int & 0xFF,
            0, 0, 0, 0
        ]
        msg = can.Message(arbitration_id=can_id, data=data, is_extended_id=True)
        self.bus.send(msg)

    # ------------------------------------------------------------------
    def send_current_a(self, current_a):
        """전류(토크) 명령 [A] - servo mode CAN_PACKET_SET_CURRENT (id = 1<<8 | motor_id, int32 mA)"""
        cur_int = int(current_a * 1000)
        can_id = (1 << 8) | self.motor_id
        data = [
            (cur_int >> 24) & 0xFF, (cur_int >> 16) & 0xFF,
            (cur_int >> 8) & 0xFF, cur_int & 0xFF,
            0, 0, 0, 0
        ]
        msg = can.Message(arbitration_id=can_id, data=data, is_extended_id=True)
        self.bus.send(msg)

    # ------------------------------------------------------------------
    def update_status(self, msg):
        """CAN 수신 메시지를 해석해 모터 상태 업데이트 + 속도 적분 위치 계산"""
        if (msg.arbitration_id & 0xFF) != self.motor_id:
            return False
        data = msg.data
        if len(data) < 8:
            return False

        pos_raw = struct.unpack(">h", data[0:2])[0]
        spd_raw = struct.unpack(">h", data[2:4])[0]
        cur_raw = struct.unpack(">h", data[4:6])[0]

        self.position_deg = pos_raw * 0.1
        self.velocity_erpm = spd_raw * 10
        self.current_a = cur_raw * 0.01
        self.temperature_c = data[6]
        self.error = data[7]

        # --- 속도 적분 (ERPM -> deg/s 로 변환 후 적분)
        # 1 ERPM = 1 전기회전/분 = (1/60)전기회전/초
        # AK80-9은 7극쌍 (pole pairs = 7) → 1 기계회전 = 7 전기회전
        mech_rps = (self.velocity_erpm / 60.0) / 7.0 / 27
        mech_deg_s = mech_rps * 360.0

        now = time.perf_counter()
        if self.last_update_time is not None:
            dt = now - self.last_update_time
            self.integrated_position_deg += mech_deg_s * dt
        self.last_update_time = now

        return True

    def recv_once(self, timeout=0.0005):
        msg = self.bus.recv(timeout)
        if msg:
            self.update_status(msg)
        return self.position_deg, self.integrated_position_deg, self.velocity_erpm, self.current_a, self.temperature_c, self.error
    
    def reset_integrated_position(self):
        """적분 위치를 0으로 리셋 (homing 용)"""
        self.integrated_position_deg = 0.0
        self.last_update_time = time.perf_counter()

    def stop(self):
        self.send_velocity_erpm(0)
        time.sleep(0.05)

    def close(self):
        try:
            self.bus.shutdown()
        except Exception:
            pass

# =====================================================================
# 단일 while 루프 기반 속도 제어 (400Hz 제어 + 60Hz 출력 + 반복)
# =====================================================================
def repeated_velocity_profile():
    motor = AK809Motor(channel="can0", motor_id=104)
    print("🔹 모터 연결 확인 중 ...")
    for _ in range(20):
        motor.recv_once(0.005)
    print("✅ 상태 수신 시작")

    # --- 제어 파라미터 ---
    freq_control = 400.0     # 제어 주기
    freq_display = 60.0      # 출력 주기
    dt_control = 1.0 / freq_control
    dt_display = 1.0 / freq_display

    v_target = 4000         # 목표 속도 (ERPM)
    accel = 10000            # 가속도 (ERPM/s)
    hold_time = 10.0          # 유지 시간 (초)
    stop_time = 1.0          # 정지 유지 (초)
    direction = 1            # 진행 방향 (+1)

    v_cmd = 0.0
    phase = "ACCEL"
    t_ref = time.perf_counter()
    t_phase_start = t_ref
    next_display = t_ref + dt_display

    print("🚀 속도 프로파일 시작 (Ctrl+C로 종료)")
    print("────────────────────────────────────────────────────────")

    try:
        next_t = time.perf_counter()
        while True:
            # --- 루프 주기 유지 ---
            t_now = time.perf_counter()
            if t_now < next_t:
                time.sleep(next_t - t_now)
                continue
            next_t += dt_control

            # === Phase logic ===
            if phase == "ACCEL":
                v_cmd += accel * dt_control
                if v_cmd >= v_target:
                    v_cmd = v_target
                    phase = "HOLD"
                    t_phase_start = t_now

            elif phase == "HOLD":
                if t_now - t_phase_start >= hold_time:
                    phase = "DECEL"

            elif phase == "DECEL":
                v_cmd -= accel * dt_control
                if v_cmd <= 0:
                    v_cmd = 0
                    phase = "STOP"
                    t_phase_start = t_now
                    motor.stop()

            elif phase == "STOP":
                # STOP 구간에서 일정 시간 대기 후 다음 사이클로
                if t_now - t_phase_start >= stop_time:
                    phase = "ACCEL"
                    v_cmd = 0
                    direction *= -1  # 원하면 -1 로 바꿔 왕복 가능

            # === 명령 송신 ===
            motor.send_velocity_erpm(direction * v_cmd)

            # === 상태 수신 ===
            pos_raw, pos_int, vel, cur, temp, err = motor.recv_once(0.0005)

            # === 60Hz 주기로 출력 ===
            if t_now >= next_display:
                elapsed = t_now - t_ref
                print(f"[{elapsed:6.2f}s] {phase:<5} | "
                      f"pos_raw={pos_raw:8.2f} | pos_int={pos_int:8.2f} | diff={pos_raw - pos_int:8.2f}"
                      f"v_cmd={v_cmd:8.0f} | vel={vel:8.0f} | "
                      f"I={cur:5.2f}A | T={temp:3d}°C | err={err}")
                next_display += dt_display

    except KeyboardInterrupt:
        print("\n🛑 중단됨. 모터 정지 중 ...")
        motor.stop()
        motor.close()


if __name__ == "__main__":
    repeated_velocity_profile()
