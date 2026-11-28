#!/usr/bin/env python3
"""시뮬레이션 영상 녹화: 3인칭 카메라(/video_cam/image) + 로봇 어안 카메라(/jetank/camera/image_raw) 를 합성해서
ffmpeg 로 H.264 (yuv420p, 짝수 해상도, faststart) MP4 로 저장한다. 아이폰에서 바로 재생된다.

시뮬레이션 시간(header.stamp) 기준으로 프레임을 맞추므로 실시간보다 느리게 돌아도 영상 속도는 실제와 같다.
"""
import os
import shutil
import subprocess

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

try:
    import cv2
except ImportError:
    cv2 = None


def to_bgr(msg):
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(msg.encoding, 3)
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if ch == 1:
        return np.repeat(a, 3, axis=2)
    a = a[:, :, :3]
    return a[:, :, ::-1].copy() if msg.encoding.startswith('rgb') else a.copy()


class Recorder(Node):
    def __init__(self):
        super().__init__('video_recorder')
        p = lambda n, v: self.declare_parameter(n, v).value
        self.out = os.path.expanduser(p('output', '~/jetank_videos/sim.mp4'))
        self.fps = float(p('fps', 30.0))
        self.duration = float(p('duration', 60.0))  # 시뮬레이션 초
        self.title = str(p('title', 'JETANK sim'))
        self.crf = int(p('crf', 26))
        self.main_topic = p('main_topic', '/video_cam/image')
        self.inset_topic = p('inset_topic', '/jetank/camera/image_raw')
        os.makedirs(os.path.dirname(self.out) or '.', exist_ok=True)
        self.inset = None
        self.proc = None
        self.t0 = None
        self.next_t = None
        self.frames = 0
        self.size = None
        self.closed = False
        self.create_subscription(Image, self.main_topic, self.on_main, qos_profile_sensor_data)
        self.create_subscription(Image, self.inset_topic, self.on_inset, qos_profile_sensor_data)
        self.get_logger().info(f'녹화 대기: {self.main_topic} (+{self.inset_topic}) -> {self.out}, {self.duration:.0f}s')

    def on_inset(self, msg):
        self.inset = to_bgr(msg)

    def start(self, w, h):
        w, h = w - w % 2, h - h % 2
        self.size = (w, h)
        ff = shutil.which('ffmpeg')
        if ff is None:
            raise RuntimeError('ffmpeg 가 없습니다: sudo apt install ffmpeg')
        cmd = [ff, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{w}x{h}',
               '-r', f'{self.fps:g}', '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', str(self.crf),
               '-pix_fmt', 'yuv420p', '-profile:v', 'high', '-level', '4.1', '-movflags', '+faststart', self.out]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        self.get_logger().info(f'녹화 시작 {w}x{h} @ {self.fps:g}fps')

    def compose(self, frame):
        w, h = self.size
        f = frame[:h, :w]
        if self.inset is not None and cv2 is not None:
            s = int(h * 0.42)
            ins = cv2.resize(self.inset, (s, s), interpolation=cv2.INTER_LINEAR)
            m = 12
            f[m:m + s, w - s - m:w - m] = ins
            cv2.rectangle(f, (w - s - m - 2, m - 2), (w - m + 1, m + s + 1), (255, 255, 255), 2)
            cv2.putText(f, 'onboard camera 224x224 BGR', (w - s - m, m + s + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (20, 20, 20), 4, cv2.LINE_AA)
            cv2.putText(f, 'onboard camera 224x224 BGR', (w - s - m, m + s + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255), 2, cv2.LINE_AA)
        if cv2 is not None:
            t = 0.0 if self.t0 is None or self.next_t is None else self.next_t - self.t0
            cv2.putText(f, f'{self.title}   t={t:5.1f}s', (16, h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (20, 20, 20), 4, cv2.LINE_AA)
            cv2.putText(f, f'{self.title}   t={t:5.1f}s', (16, h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (255, 255, 255), 2, cv2.LINE_AA)
        return np.ascontiguousarray(f)

    def on_main(self, msg):
        if self.closed:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        img = to_bgr(msg)
        if self.proc is None:
            self.start(img.shape[1], img.shape[0])
            self.t0 = self.next_t = t
        frame = self.compose(img)
        while self.next_t <= t + 1e-6:
            self.proc.stdin.write(frame.tobytes())
            self.frames += 1
            self.next_t += 1.0 / self.fps
        if t - self.t0 >= self.duration:
            self.finish()

    def finish(self):
        if self.closed:
            return
        self.closed = True
        if self.proc is not None:
            self.proc.stdin.close()
            self.proc.wait()
            mb = os.path.getsize(self.out) / 1e6 if os.path.exists(self.out) else 0
            self.get_logger().info(f'녹화 완료: {self.out} ({self.frames} frames, {mb:.1f} MB)')
        raise SystemExit


def main():
    rclpy.init()
    n = Recorder()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    try:
        n.closed = False if n.proc is not None and not n.proc.stdin.closed else True
        n.finish()
    except SystemExit:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
