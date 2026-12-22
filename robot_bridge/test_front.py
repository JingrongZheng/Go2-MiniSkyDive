import asyncio
import time

import cv2
import numpy as np
from aiohttp.test_utils import TestClient, TestServer
from front import Camera, app_for


async def check():
    camera = Camera()
    async with TestClient(TestServer(app_for(camera))) as client:
        assert (await client.get('/')).status == 200
        assert (await client.get('/frame.jpg')).status == 503
        frame = camera.source.rectify(np.full((720, 1280, 3), 128, np.uint8))
        assert frame.shape == (352, 640, 3)
        camera.latest = (time.monotonic(), cv2.imencode('.jpg', frame)[1].tobytes())
        response = await client.get('/frame.jpg')
        assert response.status == 200 and response.content_type == 'image/jpeg'
        camera.latest = (time.monotonic()-1, camera.latest[1])
        assert (await client.get('/frame.jpg')).status == 503
        print(await (await client.get('/status')).json())


if __name__ == '__main__':
    asyncio.run(check())
