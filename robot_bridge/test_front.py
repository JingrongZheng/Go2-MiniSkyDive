import asyncio
import time

import cv2
from aiohttp.test_utils import TestClient, TestServer
from front import Camera, app_for


async def check():
    camera = Camera()
    async with TestClient(TestServer(app_for(camera))) as client:
        assert (await client.get('/')).status == 200
        assert (await client.get('/frame.jpg')).status == 503
        camera.source.open()
        try:
            frame, z, color_ms, depth_ms = camera.source.read()
        finally:
            camera.source.close()
        assert frame.shape == (480, 640, 3) and z.shape == (480, 640)
        camera.latest = (time.monotonic(), cv2.imencode('.jpg', frame)[1].tobytes(),
                         z, camera.source.intrinsics, color_ms, depth_ms)
        response = await client.get('/frame.jpg')
        assert response.status == 200 and response.content_type == 'image/jpeg'
        camera.latest = (time.monotonic()-1, camera.latest[1])
        assert (await client.get('/frame.jpg')).status == 503
        print(await (await client.get('/status')).json())


if __name__ == '__main__':
    asyncio.run(check())
