import argparse
import io
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PIL import Image


def encode(msg, width, height, quality):
    mode, layout, channels = {
        'rgb8': ('RGB', 'RGB', 3), 'bgr8': ('RGB', 'BGR', 3),
        'mono8': ('L', 'L', 1), 'rgba8': ('RGB', 'RGBX', 4),
        'bgra8': ('RGB', 'BGRX', 4),
    }[msg.encoding.lower()]
    if msg.step < msg.width * channels or len(msg.data) != msg.height * msg.step:
        raise ValueError('Invalid camera stride')
    image = Image.frombytes(mode, (msg.width, msg.height), bytes(msg.data), 'raw', layout, msg.step, 1)
    image.thumbnail((width, height), Image.BILINEAR)
    out = io.BytesIO()
    image.save(out, 'JPEG', quality=quality)
    return out.getvalue()


class Frames:
    def __init__(self):
        self.changed = threading.Condition()
        self.viewers = 0
        self.latest = None

    def publish(self, jpg):
        with self.changed:
            if self.viewers:
                self.latest = jpg
                self.changed.notify_all()


class Stream(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(3)
        self.request.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
        super().setup()

    def do_GET(self):
        if self.path != '/stream.mjpg':
            self.send_error(404)
            return
        frames = self.server.frames
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        last = None
        with frames.changed:
            frames.viewers += 1
        try:
            while True:
                with frames.changed:
                    if not frames.changed.wait_for(lambda: frames.latest is not last, timeout=4):
                        return
                    last = frames.latest
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(last)
                                 + last + b'\r\n')
        except OSError:
            pass
        finally:
            with frames.changed:
                frames.viewers -= 1
                if not frames.viewers:
                    frames.latest = None



def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/camera/color/image_raw')
    parser.add_argument('--bind', default='0.0.0.0')
    parser.add_argument('--fps', type=int, default=15)
    parser.add_argument('--quality', type=int, default=60)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    args = parser.parse_args()
    if not (1 <= args.fps <= 30 and 1 <= args.quality <= 95 and min(args.width, args.height) > 0):
        parser.error('fps 1..30, quality 1..95, dimensions must be positive')

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image as RosImage

    server = ThreadingHTTPServer((args.bind, 8081), Stream)
    frames = server.frames = Frames()
    rclpy.init(args=[])
    node = rclpy.create_node('m3_mjpeg')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    subscription = None
    next_frame = 0.0

    def receive(msg):
        nonlocal next_frame
        now = time.monotonic()
        if not frames.viewers or now < next_frame:
            return
        period = 1 / args.fps
        next_frame = max(next_frame + period, now + period * 0.5)
        try:
            frames.publish(encode(msg, args.width, args.height, args.quality))
        except (KeyError, ValueError, OSError) as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=5)

    def check_viewers():
        nonlocal subscription
        if frames.viewers and subscription is None:
            subscription = node.create_subscription(RosImage, args.topic, receive, qos)
        elif not frames.viewers and subscription is not None:
            node.destroy_subscription(subscription)
            subscription = None

    node.create_timer(0.25, check_viewers)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'{args.topic} -> http://{args.bind}:8081/stream.mjpg')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
