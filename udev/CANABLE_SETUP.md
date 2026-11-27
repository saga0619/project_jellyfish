# CANable2 자동 설정 가이드 (slcan 모드)

CANable2 USB CAN 어댑터를 컴퓨터에 연결할 때마다 자동으로 `can0`으로 설정되도록 하는 방법입니다.

**중요**: 이 가이드는 CANable2가 **slcan 모드**로 동작하는 경우에 해당합니다 (`/dev/ttyACM0`으로 인식).

## 파일 구성

- `99-canable.rules` - udev 규칙 파일
- `setup-canable2.sh` - 자동 설정 스크립트
- `install-canable-udev.sh` - 설치 스크립트

## 설치 방법

### 1. 설치 스크립트 실행

```bash
sudo ./install-canable-udev.sh
```

설치 스크립트는 다음 작업을 수행합니다:
- `setup-canable2.sh`를 `/usr/local/bin/`에 복사
- `99-canable.rules`를 `/etc/udev/rules.d/`에 복사
- 로그 파일 생성 (`/var/log/canable2-setup.log`)
- udev 규칙 리로드

### 2. 장치 연결 테스트

1. CANable2를 뽑았다가 다시 꽂습니다
2. 인터페이스 확인:
   ```bash
   ip link show can0
   ```

3. 로그 확인:
   ```bash
   cat /var/log/canable2-setup.log
   ```

## 동작 원리

1. **장치 연결 감지**: CANable2를 USB에 연결하면 udev가 감지 (`/dev/ttyACM0`)
2. **규칙 매칭**: VID/PID가 `16d0:117e`인 tty 장치를 찾음
3. **스크립트 실행**: `setup-canable2.sh`가 자동으로 실행됨
4. **인터페이스 설정**:
   - slcand 데몬 시작 (`/dev/ttyACM0` → `can0`)
   - Bitrate를 1Mbps로 설정 (s8 코드)
   - 인터페이스를 UP 상태로 전환

## slcan vs gs_usb

CANable2는 두 가지 모드로 작동 가능:
- **slcan 모드**: `/dev/ttyACM0`로 인식, serial line CAN 사용 (이 가이드)
- **gs_usb 모드**: 네트워크 인터페이스로 직접 인식 (펌웨어 변경 필요)

현재 시스템은 slcan 모드로 설정되어 있습니다.

## 설정 변경

### Bitrate 변경

`setup-canable2.sh` 파일의 `BITRATE_CODE` 변수를 수정:

```bash
sudo nano /usr/local/bin/setup-canable2.sh
```

```bash
BITRATE_CODE="s8"  # s8 = 1Mbps
```

**Bitrate 코드 표**:
- `s8` = 1000 kbps (1 Mbps)
- `s7` = 800 kbps
- `s6` = 500 kbps
- `s5` = 250 kbps
- `s4` = 125 kbps
- `s3` = 100 kbps

### VID/PID 확인 및 변경

CANable2 장치의 VID/PID 확인:

```bash
# 방법 1: lsusb로 확인
lsusb | grep -i "16d0\|can"

# 방법 2: ttyACM 장치 확인
ls -l /dev/ttyACM*

# 방법 3: udevadm으로 확인
udevadm info -a -n /dev/ttyACM0 | grep -E 'idVendor|idProduct'
```

현재 설정된 VID/PID: `16d0:117e` (MCS CANable2)

다른 VID/PID인 경우 `99-canable.rules` 수정:

```bash
sudo nano /etc/udev/rules.d/99-canable.rules
```

VID/PID를 실제 값으로 변경 후:

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

## 문제 해결

### 장치가 can0으로 안 잡히는 경우

1. **로그 확인**:
   ```bash
   cat /var/log/canable2-setup.log
   ```

2. **VID/PID 확인**:
   ```bash
   lsusb
   ```

3. **udev 규칙 테스트**:
   ```bash
   # CANable2 장치가 can1으로 잡혔다고 가정
   sudo udevadm test /sys/class/net/can1
   ```

4. **수동으로 테스트**:
   ```bash
   sudo /usr/local/bin/setup-canable2.sh can1
   ```

### 권한 문제

일반 사용자가 CAN 인터페이스를 사용하려면:

```bash
sudo usermod -a -G dialout $USER
```

로그아웃 후 다시 로그인

### udev 규칙 제거

자동 설정을 비활성화하려면:

```bash
sudo rm /etc/udev/rules.d/99-canable.rules
sudo rm /usr/local/bin/setup-canable2.sh
sudo udevadm control --reload-rules
```

## 로그 모니터링

실시간으로 로그 확인:

```bash
tail -f /var/log/canable2-setup.log
```

## 기존 activate_can.sh와의 관계

- `activate_can.sh`: 수동으로 CAN 설정 (개발/테스트용)
- udev 자동 설정: 장치 연결 시 자동으로 설정 (운영/편의성)

둘 다 같은 bitrate (1000000)를 사용하므로 호환됩니다.

## 수동 설정 방법

자동 설정이 작동하지 않을 경우 수동으로 설정:

```bash
# 1. can-utils 설치 (최초 1회)
sudo apt install -y can-utils

# 2. slcand로 can0 생성 (1Mbps)
sudo slcand -o -c -s8 /dev/ttyACM0 can0

# 3. can0 활성화
sudo ip link set can0 up

# 4. 확인
ip link show can0
```

## 예제: 설치 및 테스트 전체 과정

```bash
# 1. 설치
cd ~/project_jellyfish
sudo ./install-canable-udev.sh

# 2. CANable2 뽑았다가 다시 꽂기

# 3. 2-3초 대기 (자동 설정 완료까지)

# 4. 확인
ip link show can0
# 출력 예:
# 4: can0: <NOARP,UP,LOWER_UP> mtu 16 qdisc pfifo_fast state UP mode DEFAULT group default qlen 10
#     link/can

# 5. 로그 확인
cat /var/log/canable2-setup.log
# 출력 예:
# 2025-11-10 23:47:00 - CANable2 detected on /dev/ttyACM0
# 2025-11-10 23:47:02 - Starting slcand on /dev/ttyACM0 with bitrate s8
# 2025-11-10 23:47:03 - Bringing up can0
# 2025-11-10 23:47:03 - SUCCESS: can0 is UP (slcan mode, bitrate=s8 => 1Mbps)

# 6. CAN 통신 테스트 (옵션)
cansend can0 123#DEADBEEF

# 7. 프로그램 실행
python3 main.py
```

## 재부팅 후에도 작동

- udev 규칙은 시스템 시작 시 자동으로 로드됩니다
- 재부팅 후 CANable2를 연결하면 자동으로 can0으로 설정됩니다
- 별도의 설정이나 스크립트 실행 필요 없음

## 참고 사항

- 이 설정은 **slcan 모드** CANable2용입니다
- 장치는 `/dev/ttyACM0`로 인식되어야 합니다
- VID/PID: `16d0:117e` (MCS CANable2)
- slcand 데몬을 통해 serial line CAN 사용
- gs_usb 모드로 변경하려면 펌웨어를 재설치해야 합니다

## slcand 프로세스 관리

```bash
# slcand 프로세스 확인
ps aux | grep slcand

# slcand 종료
sudo killall slcand

# can0 인터페이스 내리기
sudo ip link set can0 down
```
