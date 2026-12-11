"""Bounded latest-only dispatch. Inference never blocks sensor/LIO ingestion."""
import json
import os
from pathlib import Path
import queue
import select
import subprocess
import sys
import threading
import time

MAX_BYTES = 16 * 1024 * 1024


def identity(frame):
    return tuple(frame.get('generation', [])), frame.get('resets', 0), frame.get('source_epoch', 0)


class DenoiseDispatch:
    def __init__(self, weights, capture=None):
        self.weights = Path(weights)
        self.capture = Path(capture) if capture else None
        self.pending = queue.Queue(maxsize=1)
        self.lock = threading.Lock()
        self.session = None
        self.version = 0
        self.completed = None
        self.error = None
        self.process = None
        self.closing = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name='denoise-dispatch')
        self.thread.start()

    def invalidate(self):
        with self.lock:
            self.session = None
            self.version += 1
            self.completed = None
        try:
            self.pending.get_nowait()
        except queue.Empty:
            pass

    def submit(self, frame):
        if frame.get('state') != 'tracking':
            self.invalidate()
            return
        current = identity(frame)
        with self.lock:
            if current != self.session:
                self.session, self.completed, self.error = current, None, None
                self.version += 1
            version = self.version
        evidence = frame.get('denoise_evidence')
        if not evidence or not evidence['complete']:
            with self.lock:
                self.session, self.completed, self.error = None, None, 'evidence_unavailable_or_capacity'
            return
        # Native frames are immutable after submission; the queue has a single latest slot.
        try:
            self.pending.get_nowait()
        except queue.Empty:
            pass
        try:
            self.pending.put_nowait(dict(frame, _dispatch_epoch=version))
        except queue.Full:
            pass

    def view(self, frame):
        with self.lock:
            completed, error = self.completed, self.error
            if completed and identity(frame) == self.session:
                value, completed_at = completed
                result = value.get('result')
                if (result and identity(result) == identity(frame)
                        and 0 <= frame['time_ns'] - result['time_ns'] <= 1_000_000_000
                        and result['sequence'] <= frame['sequence']
                        and time.monotonic() - completed_at <= 1):
                    return value
            return {'state': 'unavailable' if error else 'pending',
                    'reason': error or 'waiting_for_current_frame', 'result': None}

    def _publish(self, frame, value):
        with self.lock:
            if identity(frame)==self.session and frame.get('_dispatch_epoch')==self.version:
                self.completed=(value,time.monotonic())
                self.error=value.get('reason') if value['state']!='ready' else None

    def _stop_process(self):
        if self.process is not None:
            self.process.terminate()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process.stdin.close()
            self.process.stdout.close()
            self.process = None

    def _run(self):
        try:
            while not self.closing.is_set():
                try:
                    frame = self.pending.get(timeout=.1)
                except queue.Empty:
                    continue
                try:
                    cold = self.process is None
                    if cold:
                        env = dict(os.environ, OPENBLAS_NUM_THREADS='2', OMP_NUM_THREADS='2')
                        self.process = subprocess.Popen([sys.executable, str(Path(__file__).with_name('online_denoise.py')),
                                                         '--weights', str(self.weights)],
                                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env, bufsize=0)
                        os.set_blocking(self.process.stdin.fileno(), False)
                    encoded = json.dumps(frame, separators=(',', ':')).encode() + b'\n'
                    if len(encoded) > MAX_BYTES:
                        raise ValueError('inference_input_capacity')
                    # Only this dedicated thread touches the worker's pipes.
                    deadline = time.monotonic() + (15 if cold else 3)
                    remaining = memoryview(encoded)
                    while remaining:
                        timeout = deadline - time.monotonic()
                        if timeout <= 0 or not select.select([], [self.process.stdin], [], timeout)[1]:
                            raise TimeoutError('inference_input_timeout')
                        try:
                            sent = os.write(self.process.stdin.fileno(), remaining)
                            remaining = remaining[sent:]
                        except BlockingIOError:
                            continue
                    line = bytearray()
                    while not line.endswith(b'\n'):
                        timeout = deadline - time.monotonic()
                        if timeout <= 0 or not select.select([self.process.stdout], [], [], timeout)[0]:
                            raise TimeoutError('inference_output_timeout')
                        chunk = os.read(self.process.stdout.fileno(), 65536)
                        if not chunk or len(line)+len(chunk)>MAX_BYTES:
                            raise ValueError('invalid_inference_output')
                        line.extend(chunk)
                    value = json.loads(line)
                    if self.capture is not None and (value.get('result') or {}).get('raw_hit_cells', 0)>0:
                        self.capture.write_bytes(encoded)
                        self.capture = None
                    self._publish(frame,value)
                except (OSError, ValueError, KeyError, TypeError):
                    self._stop_process()
                    with self.lock:
                        self.completed, self.error = None, 'inference_failed'
                    self.closing.wait(1)
        finally:
            self._stop_process()

    def close(self):
        self.closing.set()
        # Worker process belongs to this dispatcher; closing a blocked pipe wakes the thread.
        if self.process is not None:
            try:
                self.process.terminate()
            except ProcessLookupError:
                pass
        self.thread.join(timeout=3)
