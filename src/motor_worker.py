import multiprocessing as mp
import time
import logging
import math


def motor_worker_process(port, baudrate, cmd_queue, status_queue, tick=0.016):
    """
    모터 제어 프로세스
    - 별도의 프로세스에서 실행되어 GIL 영향 없음
    - cmd_queue로 명령 수신
    - status_queue로 상태 전송
    """
    # 프로세스 내부에서 driver 생성
    from drivers.motor_driver import Driver
    
    try:
        drv = Driver(port=port, baudrate=baudrate)
        drv.connect()
        logging.info(f"MotorWorker process connected on {port}")
    except Exception as e:
        logging.error(f"MotorWorker process connection failed: {e}")
        return
    
    # Wave motion 상태
    wave_running = False
    wave_start_time = 0.0
    wave_last_update = 0.0  # 마지막 wave 명령 전송 시간
    wave_amplitude = 1.0
    wave_frequency = 0.5
    wave_vel = 60
    wave_acc = 10000
    
    t0 = time.perf_counter()
    logging.info(f"MotorWorker process started with tick={tick:.4f}s (~{1/tick:.1f}Hz)")
    
    try:
        while True:
            now_rel = time.perf_counter() - t0
            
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
                        wave_start_time = time.perf_counter()
                        wave_last_update = 0.0  # 즉시 첫 명령 전송
                        wave_running = True
                        logging.info(f"Wave motion started: {wave_frequency}Hz (20Hz update), {wave_amplitude}°")
                    
                    elif cmd_type == 'wave_stop':
                        wave_running = False
                        logging.info("Wave motion stopped")
                        
                except Exception as e:
                    logging.error(f"Command processing error: {e}")
            
            # 모터 상태 폴링
            try:
                st = drv.poll()
                st["time"] = now_rel
                
                # status_queue가 가득 차지 않도록 이전 상태 제거
                while not status_queue.empty():
                    try:
                        status_queue.get_nowait()
                    except:
                        break
                
                status_queue.put(st)
            except Exception as e:
                logging.error(f"MotorWorker poll error: {e}")
            
            # Wave motion 처리 (20Hz로 제한하여 poll() 속도 유지)
            if wave_running:
                try:
                    current_time = time.perf_counter()
                    # 50ms(20Hz)마다만 wave 명령 전송
                    if current_time - wave_last_update >= 0.04:
                        elapsed_time = current_time - wave_start_time
                        target_pos = wave_amplitude * (1 - math.cos(2 * math.pi * wave_frequency * elapsed_time))
                        drv.move(target_pos, wave_vel, wave_acc, 0)
                        wave_last_update = current_time
                except Exception as e:
                    logging.error(f"Wave motion error: {e}")
                    wave_running = False
            
            # 다음 틱까지 대기
            time.sleep(tick)
            
    finally:
        try:
            drv.client.close()
        except:
            pass
        logging.info("MotorWorker process stopped")


class MotorWorker:
    """
    모터 워커 프로세스 래퍼
    - multiprocessing으로 별도 프로세스에서 실행
    - Queue를 통한 명령/상태 통신
    """
    def __init__(self, port, baudrate, tick=0.016):
        self.port = port
        self.baudrate = baudrate
        self.tick = tick
        
        # 프로세스 간 통신용 Queue
        self.cmd_queue = mp.Queue()
        self.status_queue = mp.Queue()
        
        self.process = None
        self.stat = {}
        
    def start(self):
        """워커 프로세스 시작"""
        self.process = mp.Process(
            target=motor_worker_process,
            args=(self.port, self.baudrate, self.cmd_queue, self.status_queue, self.tick),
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
