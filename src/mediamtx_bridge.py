#!/usr/bin/env python3
"""Publish MediaMTX's MJPEG vision stream on the same topics camera_ros uses.

MediaMTX owns the camera (hardware H.264 for viewers, MJPEG for vision). This node pulls the
MJPEG stream without decoding it and publishes sensor_msgs/CompressedImage plus a CameraInfo
with the identical stamp, so apriltag_ros (CameraSubscriber) and YOLO need no changes.
"""
import subprocess
import threading
import time

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage

SOI, EOI = b'\xff\xd8', b'\xff\xd9'


class MediaMtxBridge(Node):
    def __init__(self):
        super().__init__('cam0')
        self.url = self.declare_parameter('url', 'rtsp://127.0.0.1:8554/cam_vision').value
        self.frame_id = self.declare_parameter('frame_id', 'camera').value
        info_file = self.declare_parameter('camera_info_file', '').value
        image_topic = self.declare_parameter('image_topic', '/cam0/image_raw/compressed').value
        info_topic = self.declare_parameter('info_topic', '/cam0/camera_info').value
        width = self.declare_parameter('width', 640).value
        height = self.declare_parameter('height', 480).value
        # Like camera_ros: with no calibration file, publish an uncalibrated CameraInfo so
        # CameraSubscriber consumers (apriltag_ros) still receive frames.
        self.info = self._load_info(info_file) if info_file else CameraInfo(width=width, height=height)
        self.pub_img = self.create_publisher(CompressedImage, image_topic, 1)
        self.pub_info = self.create_publisher(CameraInfo, info_topic, 1)
        self.frames = 0
        self.create_timer(10.0, self._report)
        threading.Thread(target=self._run, daemon=True).start()

    def _load_info(self, path):
        with open(path) as f:
            c = yaml.safe_load(f)
        m = CameraInfo()
        m.width, m.height = c['image_width'], c['image_height']
        m.distortion_model = c.get('distortion_model', 'plumb_bob')
        m.k = c['camera_matrix']['data']
        m.d = c['distortion_coefficients']['data']
        m.r = c['rectification_matrix']['data']
        m.p = c['projection_matrix']['data']
        return m

    def _run(self):
        # Self-healing: if the stream drops or MediaMTX restarts, reconnect with backoff.
        backoff = 1.0
        while rclpy.ok():
            cmd = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-rtsp_transport', 'tcp',
                   '-i', self.url, '-c', 'copy', '-f', 'mjpeg', '-']
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE)
            buf = b''
            try:
                while True:
                    chunk = proc.stdout.read1(1 << 16)
                    if not chunk:
                        break
                    buf += chunk
                    while True:
                        s = buf.find(SOI)
                        e = buf.find(EOI, s + 2) if s >= 0 else -1
                        if e < 0:
                            break
                        self._publish(buf[s:e + 2])
                        buf = buf[e + 2:]
                        backoff = 1.0
            finally:
                proc.kill()
            self.get_logger().warn(f'stream {self.url} ended, reconnecting in {backoff:.0f} s')
            time.sleep(backoff)
            backoff = min(backoff * 2, 10.0)

    def _publish(self, jpeg):
        stamp = self.get_clock().now().to_msg()
        img = CompressedImage()
        img.header.stamp, img.header.frame_id = stamp, self.frame_id
        img.format = 'jpeg'
        img.data = jpeg
        self.pub_img.publish(img)
        self.info.header.stamp, self.info.header.frame_id = stamp, self.frame_id
        self.pub_info.publish(self.info)
        self.frames += 1

    def _report(self):
        self.get_logger().info(f'{self.frames / 10.0:.1f} fps from {self.url}')
        self.frames = 0


def main():
    rclpy.init()
    rclpy.spin(MediaMtxBridge())


if __name__ == '__main__':
    main()
