"""Read-only, demand-encoded previews; image work never runs in the ROS callback."""
from io import BytesIO
import threading
import time


class PreviewFrame:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.encode_lock = threading.Lock()
        self.latest = None
        self.received = 0.0
        self.jpeg = None
        self.encoded_at = float('-inf')
        self.encoded_received = 0.0

    def receive(self, message):
        with self.lock:
            self.latest, self.received = message, self.clock()

    def snapshot(self):
        from PIL import Image
        with self.encode_lock:
            now = self.clock()
            with self.lock:
                message, received = self.latest, self.received
            if message is None or now - received > 1.0:
                return None
            if self.jpeg is not None and now - self.encoded_at < 0.2:
                return self.jpeg, now - self.encoded_received
            if message.encoding not in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
                return None
            channels = 4 if 'a' in message.encoding else 3
            mode = 'RGBA' if channels == 4 else 'RGB'
            raw_mode = {'rgb8': 'RGB', 'bgr8': 'BGR', 'rgba8': 'RGBA', 'bgra8': 'BGRA'}[message.encoding]
            if message.step < message.width * channels or len(message.data) < message.step * message.height:
                return None
            image = Image.frombytes(mode, (message.width, message.height), bytes(message.data),
                                    'raw', raw_mode, message.step, 1).convert('RGB')
            image.thumbnail((640, 480))
            stream = BytesIO()
            image.save(stream, format='JPEG', quality=70)
            self.jpeg = stream.getvalue()
            self.encoded_at, self.encoded_received = now, received
            age = self.clock() - received
            return (self.jpeg, age) if age <= 1.0 else None


class CameraPreviews:
    TOPICS = {'global': '/camera_global/d435/color/image_raw',
              'right_wrist': '/camera_right/color/image_raw'}

    def __init__(self, node):
        from sensor_msgs.msg import Image
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.frames = {key: PreviewFrame() for key in self.TOPICS}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [node.create_subscription(Image, topic, self.frames[key].receive, qos)
                              for key, topic in self.TOPICS.items()]

    def snapshot(self, camera):
        return self.frames[camera].snapshot()
