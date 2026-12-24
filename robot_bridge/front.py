"""Read-only front camera preview. No ROS publishers or motion API."""
import argparse
import gzip
import ctypes as ct
import numpy as np
import threading
import time
from pathlib import Path

import cv2
from aiohttp import web


class D435:
    intrinsics = None

    def __init__(self):
        self.handle = ct.c_void_p()
        self.lib = ct.CDLL(str(Path(__file__).resolve().with_name("libgo2_d435.so")))
        self.lib.d435_error.restype = ct.c_char_p
        self.lib.d435_open.argtypes = [ct.POINTER(ct.c_void_p)]
        self.lib.d435_read.argtypes = [
            ct.c_void_p, np.ctypeslib.ndpointer(np.uint8, shape=(480, 640, 3), flags="C_CONTIGUOUS"),
            np.ctypeslib.ndpointer("<f4", shape=(480, 640), flags="C_CONTIGUOUS"),
            ct.POINTER(ct.c_double)]
        self.lib.d435_close.argtypes = [ct.c_void_p]
        self.lib.d435_close.restype = None

    def check(self, result):
        if result:
            raise RuntimeError(self.lib.d435_error().decode(errors="replace"))

    def open(self):
        if self.handle.value:
            raise RuntimeError("D435 already open")
        self.check(self.lib.d435_open(ct.byref(self.handle)))

    def read(self):
        if not self.handle.value:
            raise RuntimeError("D435 closed")
        bgr = np.empty((480, 640, 3), np.uint8)
        z = np.empty((480, 640), "<f4")
        info = (ct.c_double * 12)()
        self.check(self.lib.d435_read(self.handle, bgr, z, info))
        self.intrinsics = dict(width=640, height=480, fx=info[2], fy=info[3],
                               cx=info[4], cy=info[5], model=int(info[6]), coeffs=info[7:12])
        return bgr, z, info[0], info[1]

    def close(self):
        self.lib.d435_close(self.handle)
        self.handle.value = None


class Camera:
    def __init__(self, source=None):
        self.source = source if source is not None else D435()
        self.latest = None
        self.error = '等待 D435'
        self.done = threading.Event()

    def capture(self):
        while not self.done.is_set():
            opened = False
            try:
                self.source.open()
                opened = True
                next_frame = 0
                while not self.done.is_set():
                    image, z, color_ms, depth_ms = self.source.read()
                    now = time.monotonic()
                    if now < next_frame:
                        continue
                    next_frame = now + 1 / 12
                    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 78])
                    if not ok:
                        raise RuntimeError('JPEG 编码失败')
                    self.latest = (now, jpeg.tobytes(), z, self.source.intrinsics, color_ms, depth_ms)
                    self.error = ''
            except Exception as exc:
                self.latest = None
                self.error = str(exc)
            finally:
                if opened:
                    self.source.close()
            self.done.wait(2)


def app_for(camera):
    app = web.Application()

    async def page(request):
        return web.FileResponse(Path(__file__).with_name('front.html'))

    async def frame(request):
        sample = camera.latest
        if not sample or time.monotonic() - sample[0] > .6:
            raise web.HTTPServiceUnavailable(text=camera.error or '画面已过期')
        stamp, data, z, k, color_ms, depth_ms = sample
        headers = {'Cache-Control': 'no-store', 'X-Frame': str(stamp)}
        if request.path == '/rgbd':
            import json
            import struct
            meta = json.dumps(dict(intrinsics=k, color_ms=color_ms, depth_ms=depth_ms,
                                   jpeg_bytes=len(data), depth="float32-le-m")).encode()
            data = struct.pack("<I", len(meta)) + meta + data + z.tobytes()
            if 'gzip' in [
                    token.strip() for token in request.headers.get('Accept-Encoding', '').split(',')]:
                data = gzip.compress(data, compresslevel=1)
                headers['Content-Encoding'] = 'gzip'
        return web.Response(body=data, content_type='image/jpeg' if request.path == '/frame.jpg'
                            else 'application/octet-stream',
                            headers=headers)

    async def status(request):
        return web.json_response(dict(source="D435", intrinsics=camera.source.intrinsics if camera.latest else None,
                                      takeover=Path('/tmp/go2_rc_takeover').exists()))

    app.router.add_get('/', page)
    app.router.add_get('/frame.jpg', frame)
    app.router.add_get('/rgbd', frame)
    app.router.add_get('/status', status)
    return app


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='127.0.0.1')
    args = parser.parse_args()
    camera = Camera()
    worker = threading.Thread(target=camera.capture, daemon=True)
    worker.start()
    try:
        web.run_app(app_for(camera), host=args.host, port=4174)
    finally:
        camera.done.set()
        worker.join(timeout=3)
