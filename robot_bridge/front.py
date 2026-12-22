"""Read-only front camera preview. No ROS publishers or motion API."""
import argparse
import threading
import time
from pathlib import Path

import cv2
from aiohttp import web
from front_rgb import FrontRGB


class Camera:
    def __init__(self):
        self.source = FrontRGB()
        self.latest = (0, b'')
        self.error = '等待前摄'
        self.done = threading.Event()

    def capture(self):
        while not self.done.is_set():
            cap = None
            try:
                cap = self.source.open()
                next_frame = 0
                while not self.done.is_set():
                    ok, frame = cap.read()
                    if not ok:
                        raise RuntimeError('前摄读取失败')
                    now = time.monotonic()
                    if now < next_frame:
                        continue
                    next_frame = now + 1 / 12
                    image = self.source.rectify(frame)
                    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 78])
                    if not ok:
                        raise RuntimeError('JPEG 编码失败')
                    self.latest = (now, jpeg.tobytes())
                    self.error = ''
            except Exception as exc:
                self.error = str(exc)
            finally:
                if cap is not None:
                    cap.release()
            self.done.wait(2)


def app_for(camera):
    app = web.Application()

    async def page(request):
        return web.FileResponse(Path(__file__).with_name('front.html'))

    async def frame(request):
        stamp, data = camera.latest
        if not data or time.monotonic() - stamp > .6:
            raise web.HTTPServiceUnavailable(text=camera.error or '画面已过期')
        return web.Response(body=data, content_type='image/jpeg',
                            headers={'Cache-Control': 'no-store', 'X-Frame': str(stamp)})

    async def status(request):
        return web.json_response(dict(intrinsics=camera.source.intrinsics,
                                      takeover=Path('/tmp/go2_rc_takeover').exists()))

    app.router.add_get('/', page)
    app.router.add_get('/frame.jpg', frame)
    app.router.add_get('/status', status)
    return app


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='127.0.0.1')
    args = parser.parse_args()
    camera = Camera()
    threading.Thread(target=camera.capture, daemon=True).start()
    try:
        web.run_app(app_for(camera), host=args.host, port=4174)
    finally:
        camera.done.set()
