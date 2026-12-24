import re
import numpy as np
import json
import struct
import time
import unittest
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer
from front import Camera, app_for
from console import files, hardware_page


class ConsoleTest(unittest.TestCase):
    def test_hardware_dependencies_are_complete_and_isolated(self):
        page = hardware_page().decode()
        scripts = re.findall(r'<script src="([^"]+)"', page)
        self.assertEqual(scripts[-2:], ["providers.js", "hardware.js"])
        for script in scripts:
            self.assertTrue(files["/" + script].is_file())
        for script in ("sim/engine.js", "sim/sim.js", "sim/sim-depth.js", "engine.js", "sim.js", "sim-depth.js"):
            self.assertNotIn(script, scripts)
            self.assertNotIn("/" + script, files)


class PreviewTest(unittest.IsolatedAsyncioTestCase):
    async def test_frame_freshness_without_camera_driver(self):
        camera = Camera(source=SimpleNamespace(intrinsics={"width": 640, "height": 480}))
        async with TestClient(TestServer(app_for(camera))) as client:
            self.assertEqual((await client.get("/frame.jpg")).status, 503)
            z = np.array([[0, 1.25]], dtype="<f4")
            camera.latest = (time.monotonic(), b"sample", z, camera.source.intrinsics, 101, 102)
            response = await client.get("/frame.jpg")
            self.assertEqual(response.content_type, "image/jpeg")
            self.assertEqual(await response.read(), b"sample")
            self.assertEqual(response.headers["X-Frame"], str(camera.latest[0]))
            status = await (await client.get("/status")).json()
            self.assertEqual(status["intrinsics"], camera.source.intrinsics)
            pair = await client.get("/rgbd")
            self.assertEqual(pair.headers["X-Frame"], response.headers["X-Frame"])
            self.assertEqual(pair.headers['Content-Encoding'], 'gzip')
            body = await pair.read()
            plain = await client.get('/rgbd', headers={'Accept-Encoding':'identity'})
            self.assertNotIn('Content-Encoding', plain.headers)
            self.assertEqual(await plain.read(), body)
            size, = struct.unpack("<I", body[:4])
            metadata = json.loads(body[4:4+size])
            self.assertEqual(metadata["jpeg_bytes"], 6)
            self.assertEqual(body[4+size:], b"sample" + z.tobytes())
            camera.latest = (time.monotonic() - 1, *camera.latest[1:])
            self.assertEqual((await client.get("/rgbd")).status, 503)
            self.assertEqual((await client.get("/frame.jpg")).status, 503)
