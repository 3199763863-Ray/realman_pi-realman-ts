from io import BytesIO
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from PIL import Image
from realman_web_control.camera_preview import PreviewFrame
from realman_web_control.web_server import WebControlServer


class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.frame = PreviewFrame(lambda: self.now)

    def message(self, rgb=(255, 0, 0), encoding='rgb8', padding=0):
        pixel = bytes(rgb[::-1] if encoding == 'bgr8' else rgb)
        return SimpleNamespace(encoding=encoding, width=16, height=12,
                               step=48 + padding, data=(pixel * 16 + bytes(padding)) * 12)

    def test_missing_stale_and_unsupported_frames_are_not_served(self):
        self.assertIsNone(self.frame.snapshot())
        self.frame.receive(self.message())
        self.assertIsNotNone(self.frame.snapshot())
        self.now += 1.01
        self.assertIsNone(self.frame.snapshot())
        self.frame.receive(self.message(encoding='mono8'))
        self.assertIsNone(self.frame.snapshot())

    def test_shared_five_fps_cache_and_latest_frame(self):
        self.frame.receive(self.message())
        first, _ = self.frame.snapshot()
        self.now += .1
        self.frame.receive(self.message((0, 255, 0)))
        self.assertEqual(self.frame.snapshot()[0], first)
        self.now += .11
        latest, _ = self.frame.snapshot()
        self.assertNotEqual(latest, first)
        pixel = Image.open(BytesIO(latest)).getpixel((8, 6))
        self.assertGreater(pixel[1], 240)

    def test_bgr_rows_with_padding_are_decoded_correctly(self):
        self.frame.receive(self.message(encoding='bgr8', padding=4))
        jpeg, _ = self.frame.snapshot()
        pixel = Image.open(BytesIO(jpeg)).getpixel((8, 6))
        self.assertGreater(pixel[0], 240)
        self.assertLess(pixel[2], 15)


class PreviewEndpointTests(unittest.IsolatedAsyncioTestCase):
    async def test_jpeg_and_no_store_headers(self):
        server = WebControlServer.__new__(WebControlServer)
        server.camera_previews = SimpleNamespace(snapshot=Mock(return_value=(b'jpeg', .025)))
        response = await server._camera_image(SimpleNamespace(match_info={'camera': 'global'}))
        self.assertEqual(response.body, b'jpeg')
        self.assertEqual(response.headers['Cache-Control'], 'no-store')
        self.assertEqual(response.headers['X-Frame-Age-Ms'], '25')

    async def test_unavailable_camera_returns_503(self):
        server = WebControlServer.__new__(WebControlServer)
        server.camera_previews = None
        response = await server._camera_image(SimpleNamespace(match_info={'camera': 'right_wrist'}))
        self.assertEqual(response.status, 503)

    async def test_unknown_camera_is_not_a_topic_subscription(self):
        from aiohttp.web_exceptions import HTTPNotFound
        server = WebControlServer.__new__(WebControlServer)
        with self.assertRaises(HTTPNotFound):
            await server._camera_image(SimpleNamespace(match_info={'camera': 'other'}))


if __name__ == '__main__':
    unittest.main()
