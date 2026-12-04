"""Pi-side camera relay, sent via SSH as Python source. No persistent server.
Protocol: JPG1 + network-order uint32 metadata length, JPEG length + payloads.
Never starts/stops patrol or kills another camera owner.
"""
import json
import os
from pathlib import Path
import signal
import struct
import sys
import threading
import time
import urllib.error
import urllib.request

MAGIC = b'JPG1'
HEADER = struct.Struct('!4sII')
MAX_META = 16384
MAX_JPEG = 8 * 1024 * 1024


def send_frame(out, jpeg, meta):
    data = json.dumps(meta, separators=(',', ':'), allow_nan=False).encode()
    if not (0 < len(data) <= MAX_META and 0 < len(jpeg) <= MAX_JPEG):
        raise ValueError('Invalid frame size')
    if not (jpeg.startswith(b'\xff\xd8') and jpeg.endswith(b'\xff\xd9')):
        raise ValueError('Invalid JPEG')
    out.write(HEADER.pack(MAGIC, len(data), len(jpeg)))
    out.write(data)
    out.write(jpeg)
    out.flush()


def load_spec(source, name):
    import yaml
    config = Path(source).expanduser().resolve() / 'config'
    patrol = config / 'pi_patrol.local.yaml'
    path = None
    if patrol.is_file():
        data = yaml.safe_load(patrol.read_text()) or {}
        if data.get('camera_config'):
            path = config / str(data['camera_config'])
    if path is None:
        path = next((p for p in (config/'pi_camera.local.yaml', config/'pi_camera.yaml') if p.is_file()), None)
    if path is None or not path.is_file():
        raise RuntimeError('Actual camera YAML missing; check Pi config/pi_camera.local.yaml or patrol camera_config')
    spec = (yaml.safe_load(path.read_text()) or {})['cameras'][name]
    if not isinstance(spec.get('device_id'), str) or not spec['device_id']:
        raise ValueError(f'{name}: missing device_id in {path}')
    for key in ('width', 'height', 'fps'):
        if not 0 < float(spec[key]) <= (60 if key == 'fps' else 8192):
            raise ValueError(f'{name}: invalid {key}')
    return spec


def fetch_server(name, spec):
    url = f'http://127.0.0.1:8772/frame/{name}'
    with urllib.request.urlopen(url, timeout=2) as response:
        if response.headers.get_content_type() != 'image/jpeg':
            raise RuntimeError('Pi camera server did not return a JPEG')
        jpeg = response.read(MAX_JPEG+1)
        meta = json.loads(response.headers.get('X-Capture-Metadata', '{}'))
    if len(jpeg) > MAX_JPEG:
        raise ValueError('JPEG exceeds preview limit')
    if meta.get('name') != name or meta.get('device_id') != spec['device_id']:
        raise RuntimeError('Existing camera server identity differs from configured camera')
    meta.update(source='existing server', rotate_180=bool(spec.get('rotate_180', False)))
    return jpeg, meta


def server_stream(out, name, spec, stop, first):
    last = None
    last_new = time.monotonic()
    item = first
    interval = 1 / min(float(spec['fps']), 15.)
    while not stop.is_set():
        if item is not None:
            jpeg, meta = item
            key = (meta.get('sequence'), meta.get('stamp_ns'))
            if key != last:
                send_frame(out, jpeg, meta)
                last, last_new = key, time.monotonic()
        if time.monotonic() - last_new > 4:
            raise RuntimeError('Existing camera server has no fresh frames; not opening a second camera')
        if stop.wait(interval):
            break
        try:
            item = fetch_server(name, spec)
        except (urllib.error.URLError, TimeoutError):
            item = None


def direct_stream(out, name, spec, stop):
    import cv2
    from picamera2 import Picamera2
    from libcamera import controls
    matches = [d for d in Picamera2.global_camera_info() if d.get('Id') == spec['device_id']]
    if len(matches) != 1:
        raise RuntimeError(f'{name}: configured camera not found: {spec["device_id"]}')
    cam = None
    started = False
    try:
        cam = Picamera2(matches[0]['Num'])
        fps = min(float(spec['fps']), 15.)
        cam.configure(cam.create_video_configuration(
            main={'size': (int(spec['width']), int(spec['height'])), 'format':'RGB888'},
            controls={'FrameRate': fps}, buffer_count=4))
        if 'AfMode' in cam.camera_controls:
            cam.set_controls({'AfMode': controls.AfModeEnum.Continuous})
        cam.start()
        started = True
        seq = 0
        while not stop.is_set():
            request = cam.capture_request()
            try:
                frame = request.make_array('main').copy()
                capture = request.get_metadata()
            finally:
                request.release()
            ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                raise RuntimeError('JPEG encoding failed')
            seq += 1
            send_frame(out, encoded.tobytes(), dict(name=name, source='direct capture',
                       sequence=seq, width=int(frame.shape[1]), height=int(frame.shape[0]),
                       stamp_ns=time.time_ns(), sensor_timestamp_ns=capture.get('SensorTimestamp'),
                       rotate_180=bool(spec.get('rotate_180', False))))
    finally:
        if cam is not None:
            try:
                if started:
                    cam.stop()
            finally:
                cam.close()


def run(out, source, name, stop):
    if name not in ('rgb1', 'rgb2'):
        raise ValueError('Invalid camera name')
    spec = load_spec(source, name)
    try:
        first = fetch_server(name, spec)
    except urllib.error.URLError as exc:
        # HTTP errors, timeouts, and unhealthy servers are NOT permission to
        # acquire the camera independently. Only a refused loopback connection.
        if not isinstance(exc.reason, ConnectionRefusedError):
            raise RuntimeError(f'Existing camera server unavailable: {exc}; not opening another camera') from exc
        direct_stream(out, name, spec, stop)
    else:
        server_stream(out, name, spec, stop, first)


def main():
    # Protect binary stdout from Picamera2/library diagnostic output.
    out = os.fdopen(os.dup(1), 'wb')
    os.dup2(2, 1)
    stop = threading.Event()
    def watch_stdin():
        try:
            os.read(0, 1)
        finally:
            stop.set()
    threading.Thread(target=watch_stdin, daemon=True).start()
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    try:
        run(out, sys.argv[1], sys.argv[2], stop)
    except BrokenPipeError:
        pass
    except Exception as exc:
        print(f'Camera preview: {type(exc).__name__}: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        try:
            out.close()
        except BrokenPipeError:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
