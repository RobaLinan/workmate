#!/usr/bin/env python3
"""ROS /image_raw -> 彩色 MJPEG HTTP 流（180° 翻转），供 Frigate / go2rtc 拉取。

为什么不订阅 /image_raw/compressed：v4l2_camera 发的是 yuv422_yuy2，
image_transport 的 JPEG 编码器不支持，会退化成 mono8，画面就成了黑白。
"""
import asyncio, threading, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
import cv2, numpy as np
from aiohttp import web

PORT = 8080
FPS = 8
JPEG_QUALITY = 80
DET_TIMEOUT = 0.6  # 检测话题 5Hz，超过此时长未更新则隐藏框
latest = {'data': None, 'ts': 0.0}
lock = threading.Lock()


class Cam(Node):
    def __init__(self):
        super().__init__('mjpeg_server_node')
        self._last_proc = 0.0
        # 检测点（同一坐标系 /image_raw，画框在翻转前完成）
        # face: x,y=框中心, z=瞳距px；cat: x=框中心, y=框顶下40%取点, z=框宽px
        self.dets = {'face': None, 'cat': None}
        self.create_subscription(Image, '/image_raw', self.cb, 1)
        self.create_subscription(PointStamped, '/person_detection_2d',
                                 lambda m: self._on_det('face', m), 10)
        self.create_subscription(PointStamped, '/cat_detection_2d',
                                 lambda m: self._on_det('cat', m), 10)
        self.get_logger().info('mjpeg_server 已订阅 /image_raw（原始 YUYV，自行转彩色）')

    def _on_det(self, kind, msg):
        self.dets[kind] = (time.time(), float(msg.point.x),
                           float(msg.point.y), float(msg.point.z))

    def _draw_dets(self, img):
        # img 已 180° 翻转；检测坐标是翻转前原始帧的，这里做坐标变换
        h, w = img.shape[:2]
        now = time.time()
        for kind, det in self.dets.items():
            if det is None:
                continue
            ts, u, v, span = det
            if now - ts > DET_TIMEOUT or span <= 0:
                continue
            if kind == 'face':
                # 瞳距≈框宽 0.43 → 框宽≈2.3×瞳距，脸高≈1.3×宽
                bw = 2.3 * span
                bh = 1.3 * bw
                cx, cy = u, v
                color = (0, 255, 0)
            else:
                # 取点在框顶下 40% → 框中心 = y + 0.1×框高；猫框按方形估
                bw = span
                bh = bw
                cx, cy = u, v + 0.1 * bh
                color = (0, 160, 255)
            cx, cy = (w - 1) - cx, (h - 1) - cy
            x1 = int(max(0, cx - bw / 2))
            y1 = int(max(0, cy - bh / 2))
            x2 = int(min(w - 1, cx + bw / 2))
            y2 = int(min(h - 1, cy + bh / 2))
            if x2 - x1 < 4 or y2 - y1 < 4:
                continue
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            cv2.putText(img, kind, (x1, max(12, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)

    def _to_bgr(self, msg):
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        enc = (msg.encoding or '').lower()
        h, w = msg.height, msg.width
        if enc in ('yuv422_yuy2', 'yuyv', 'yuv422'):
            img = buf.reshape(h, w, 2)
            return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUYV)
        if enc == 'bgr8':
            return buf.reshape(h, w, 3)
        if enc == 'rgb8':
            return cv2.cvtColor(buf.reshape(h, w, 3), cv2.COLOR_RGB2BGR)
        if enc in ('mono8', '8uc1'):
            return cv2.cvtColor(buf.reshape(h, w), cv2.COLOR_GRAY2BGR)
        return None

    def cb(self, msg):
        now = time.time()
        if now - self._last_proc < 1.0 / FPS:
            return
        self._last_proc = now
        try:
            img = self._to_bgr(msg)
            if img is None:
                return
            img = cv2.flip(img, -1)          # 摄像头倒装：上下 + 左右
            self._draw_dets(img)             # 翻转后画框，文字方向正常
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if not ok:
                return
            data = buf.tobytes()
        except Exception as e:
            self.get_logger().warn(f'frame failed: {e}')
            return
        with lock:
            latest['data'] = data
            latest['ts'] = time.time()


async def stream(request):
    resp = web.StreamResponse(status=200, headers={
        'Content-Type': 'multipart/x-mixed-replace; boundary=frame',
        'Cache-Control': 'no-cache',
    })
    await resp.prepare(request)
    last = 0.0
    try:
        while True:
            with lock:
                data, ts = latest['data'], latest['ts']
            if data and ts != last and (time.time() - ts) < 3.0:
                last = ts
                await resp.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                 + str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
            await asyncio.sleep(1.0 / FPS)
    except (asyncio.CancelledError, ConnectionResetError, RuntimeError):
        pass
    return resp


async def index(request):
    with lock:
        live = latest['data'] is not None and (time.time() - latest['ts']) < 3.0
    return web.Response(text=f"MJPEG Stream - Use /stream (frames: {'live' if live else 'waiting'})")


async def main():
    # 只让 rclpy 接管 SIGINT；SIGTERM 走默认退出，否则主线程卡在 asyncio 循环，
    # systemd 停止要等满 TimeoutStopSec 才强杀
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGINT)
    node = Cam()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    app = web.Application()
    app.router.add_get('/stream', stream)
    app.router.add_get('/', index)
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    await web.TCPSite(runner, '0.0.0.0', PORT).start()
    print(f'mjpeg server listening on :{PORT} (color, {FPS}fps, flipped)', flush=True)
    while True:
        await asyncio.sleep(3600)


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
