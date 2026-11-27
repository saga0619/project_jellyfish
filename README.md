# Project Jellyfish

모터와 트레인(AK809)을 제어하는 Python 기반 제어 시스템입니다.
GUI 모드와 Headless 모드를 지원합니다.

## 구조

```
project_jellyfish/
├── drivers/            # 하드웨어 드라이버
│   ├── motor_driver.py    # 시리얼 모터 드라이버
│   └── train_driver.py    # CAN 트레인 드라이버
├── src/                # Worker 프로세스
│   ├── motor_worker.py    # Motor worker (60Hz)
│   ├── train_worker.py    # Train worker (400Hz)
│   └── arduino_worker.py  # Arduino worker (100Hz)
├── config.yaml         # 설정 파일
├── main.py             # GUI 모드 (--headless: Headless 모드, systemd 서비스)
└── run_headless.py     # Headless 모드
```

## 설치

### 의존성

```bash
pip install PyQt5 PyYAML pyserial python-can "pymodbus>=3.8"
```

### udev 규칙 (Linux)

```bash
# USB 시리얼 장치
cd udev
sudo ./install-usb-serial-udev.sh

# CANable 장치
sudo ./install-canable-udev.sh

# CAN 인터페이스 활성화
sudo ./activate_can.sh
```

### 데스크탑 아이콘 (더블클릭 실행)

GUI를 더블클릭으로 실행하려면:

```bash
# 데스크탑 아이콘 설치
./install-desktop-icon.sh
```

설치 후:
- 바탕화면에서 "Jellyfish Control GUI" 아이콘 더블클릭
- 또는 애플리케이션 메뉴에서 검색

### systemd 서비스 (부팅 시 자동 실행)

Headless 모드를 시스템 부팅 시 자동으로 실행하려면:

```bash
# 서비스 설치
./install-service.sh

# 서비스 제어
sudo systemctl start jellyfish    # 시작
sudo systemctl stop jellyfish     # 정지
sudo systemctl restart jellyfish  # 재시작
sudo systemctl status jellyfish   # 상태 확인

# 로그 확인
journalctl -u jellyfish -f        # 실시간 로그
journalctl -u jellyfish -n 100    # 최근 100줄

# 자동 시작 비활성화
sudo systemctl disable jellyfish

# 서비스 제거
sudo systemctl stop jellyfish
sudo systemctl disable jellyfish
sudo rm /etc/systemd/system/jellyfish.service
sudo systemctl daemon-reload
```

## 설정 (config.yaml)

```yaml
motor:
  port: "/dev/ttyMOTOR"
  baudrate: 38400
  wave:
    amplitude: 7.5      # 도(degrees)
    frequency: 0.5      # Hz
    velocity: 60
    acceleration: 10000

train:
  channel: "can0"
  motor_id: 104
  profile:
    velocity: 4000      # ERPM
    acceleration: 10000 # ERPM/s
    hold_time: 10.0     # 초
    stop_time: 1.0      # 초
    direction: 1        # 1 or -1

arduino:
  port: "/dev/ttyARDUINO"
  baudrate: 115200
```

## 사용법

### 1. GUI 모드

개발 및 모니터링에 적합합니다.

```bash
python3 main.py            # 자동 홈잉 없이 실행: python3 main.py --no-homing
```

**기능:**
- Motor: 홈잉, 이동, Wave motion, 반복 모드
- Train: Velocity profile, Wave motion
- 실시간 상태 모니터링
- Arduino 스위치 상태 표시
- 자동 재연결 (5초마다)

### 2. Headless 모드 (자동 운영)

Arduino 트리거 기반 자동 실행 모드입니다.

```bash
./run_headless.py
```

**동작 순서:**
1. Arduino 연결
2. **Arduino bit 2 (세 번째 비트)가 1이 될 때까지 대기**
3. Bit 2 = 1 감지 시 자동 시작:
   - Motor 연결
   - Train 연결
   - **Motor: 홈잉 → Wave motion 시작**
   - **Train: Velocity profile 시작**
4. 두 모터 동시 작동
5. 5초마다 상태 출력
6. Ctrl+C로 종료

**특징:**
- GUI 없이 완전 자동 실행
- Arduino 스위치로 자동 트리거
- 설정 파일 기반 (코드 수정 불필요)

## 아키텍처

### Driver vs Worker

- **Driver**: 하드웨어와 직접 통신하는 저수준 드라이버
  - `motor_driver.py`: 시리얼 통신으로 모터 제어
  - `train_driver.py`: CAN 통신으로 AK809 제어

- **Worker**: 실시간 제어를 위한 별도 프로세스
  - 독립 프로세스로 실행되어 GIL 영향 없음
  - Queue로 명령/상태 통신
  - 내부적으로 Driver 사용

### 명령 구조

Worker에 명령을 전송하는 방식:

```python
# Motor
motor_worker.send_command({'type': 'homing'})
motor_worker.send_command({
    'type': 'move',
    'target': 10.0,  # degrees
    'vel': 60,
    'acc': 10000,
    'wait': 0
})
motor_worker.send_command({
    'type': 'wave_start',
    'amplitude': 7.5,
    'frequency': 0.5,
    'vel': 60,
    'acc': 10000
})

# Train
train_worker.send_command({
    'type': 'start_profile',
    'velocity': 4000,  # ERPM
    'accel': 10000,
    'hold_time': 10.0,
    'stop_time': 1.0,
    'direction': 1
})

# 상태 읽기
status = motor_worker.get_status()
status = train_worker.get_status()
```

## 예제

### 사용자 정의 프로그램

Worker를 직접 사용하여 새로운 프로그램 작성:

```python
#!/usr/bin/env python3
import time
import yaml
from src.motor_worker import MotorWorker
from src.train_worker import TrainWorker

# 설정 로드
with open('config.yaml') as f:
    config = yaml.safe_load(f)

# Worker 시작
motor = MotorWorker(
    port=config['motor']['port'],
    baudrate=config['motor']['baudrate'],
    tick=0.016
)
motor.start()

train = TrainWorker(
    channel=config['train']['channel'],
    motor_id=config['train']['motor_id'],
    tick=0.0025
)
train.start()

# 명령 실행
motor.send_command({'type': 'homing'})
time.sleep(10)  # 홈잉 대기

motor.send_command({
    'type': 'wave_start',
    'amplitude': 5.0,
    'frequency': 1.0,
    'vel': 60,
    'acc': 10000
})

train.send_command({
    'type': 'start_profile',
    'velocity': 3000,
    'accel': 8000,
    'hold_time': 5.0,
    'stop_time': 1.0,
    'direction': 1
})

# 실행
try:
    while True:
        motor_st = motor.get_status()
        train_st = train.get_status()
        print(f"Motor: {motor_st.get('qdeg', 0):.2f}°")
        print(f"Train: {train_st.get('velocity', 0):.0f} ERPM")
        time.sleep(1.0)
except KeyboardInterrupt:
    pass

# 정리
motor.stop()
train.stop()
```

## Arduino 트리거

Headless 모드는 Arduino의 switch_states를 모니터링합니다:
- **Bit 0**: Train phase 전환에 사용
- **Bit 1**: Train phase 전환에 사용
- **Bit 2**: 시스템 시작 트리거 (1이 되면 자동 시작)

## 트러블슈팅

### 연결 실패

```bash
# 장치 확인
ls -l /dev/ttyMOTOR /dev/ttyARDUINO
ls -l /dev/can0

# 권한 확인
sudo usermod -a -G dialout $USER
# 로그아웃 후 다시 로그인

# CAN 인터페이스 확인
ip link show can0
```

### 로그 레벨 변경

코드에서 `logging.basicConfig(level=logging.DEBUG)`로 변경

### Motor가 Wave motion을 시작하지 않음

Wave motion은 0° 근처(±0.5°)에서만 시작 가능합니다.
먼저 홈잉을 수행하세요.

## 안전

- **E-STOP**: GUI에서 비상 정지 버튼 사용 가능
- **Ctrl+C**: Headless 모드에서 안전하게 종료
- **자동 재연결**: GUI는 5초마다 연결 재시도
- **위치 검사**: Wave motion 시작 전 위치 확인

## 개발

### 새 명령 추가

1. Worker의 프로세스 함수에서 명령 처리 추가
2. GUI 또는 headless에서 send_command() 호출

예제 (`src/motor_worker.py`):

```python
elif cmd_type == 'my_command':
    param = cmd['param']
    drv.my_function(param)
```

## 라이선스

MIT License

## 기여

Pull Request 환영합니다!
