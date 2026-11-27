"""
CSV 데이터 기록기 (디버깅용)
- 워커 프로세스 안에서 매 루프마다 한 줄씩 기록
- 시간 단위로 파일 교체, 디렉토리 전체 용량이 한도를 넘으면 오래된 파일부터 삭제
- 기록 중 에러가 나면 기록만 중단 (제어 루프에는 영향 없음)

config.yaml:
  recording:
    enabled: true
    dir: "recordings"        # 상대경로면 프로젝트 루트 기준
    rotate_minutes: 60
    max_total_mb: 5000
"""
import os
import time
import logging
import pathlib

PROJECT_ROOT = pathlib.Path(__file__).resolve().parent.parent


class CsvRecorder:
    def __init__(self, name, columns, cfg=None):
        cfg = cfg or {}
        self.enabled = bool(cfg.get('enabled', False))
        self.name = name
        self.columns = list(columns)
        d = pathlib.Path(cfg.get('dir', 'recordings'))
        self.dir = d if d.is_absolute() else PROJECT_ROOT / d
        self.rotate_sec = float(cfg.get('rotate_minutes', 60)) * 60.0
        self.max_total_bytes = float(cfg.get('max_total_mb', 5000)) * 1024 * 1024
        self.f = None
        self.opened_at = 0.0
        self.last_flush = 0.0
        self.rows = 0
        if self.enabled:
            try:
                self.dir.mkdir(parents=True, exist_ok=True)
                self._open()
            except Exception as e:
                self._fail(e)

    def _fail(self, e):
        logging.error(f"Recorder[{self.name}] disabled: {e}")
        self.enabled = False
        try:
            if self.f:
                self.f.close()
        except Exception:
            pass
        self.f = None

    def _open(self):
        if self.f:
            self.f.close()
        self._cleanup()
        stamp = time.strftime('%Y%m%d_%H%M%S')
        path = self.dir / f"{self.name}_{stamp}.csv"
        self.f = open(path, 'w', buffering=1024 * 1024)
        self.f.write(','.join(self.columns) + '\n')
        self.opened_at = time.monotonic()
        logging.info(f"Recorder[{self.name}] writing {path}")

    def _cleanup(self):
        """디렉토리의 csv 총 용량이 한도를 넘으면 오래된 파일부터 삭제"""
        files = sorted(self.dir.glob('*.csv'), key=lambda p: p.stat().st_mtime)
        total = sum(p.stat().st_size for p in files)
        while files and total > self.max_total_bytes:
            p = files.pop(0)
            total -= p.stat().st_size
            p.unlink()
            logging.info(f"Recorder[{self.name}] removed old file {p.name}")

    def write(self, values):
        if not self.enabled:
            return
        try:
            now = time.monotonic()
            if now - self.opened_at >= self.rotate_sec:
                self._open()
            self.f.write(','.join('' if v is None else str(v) for v in values) + '\n')
            self.rows += 1
            if now - self.last_flush >= 1.0:
                self.f.flush()
                self.last_flush = now
        except Exception as e:
            self._fail(e)

    def close(self):
        if self.f:
            try:
                self.f.close()
            except Exception:
                pass
            self.f = None
