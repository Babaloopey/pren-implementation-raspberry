"""vlc_streamer: camera image as H.264 video over TCP, to watch what the robot sees.

    ros2 run robot_vision vlc_streamer          (not part of the launch files)
    VLC: Media > Open Network Stream > tcp://<PI-IP>:8888

Subscribes to the camera and encodes only while somebody watches. One viewer at a time, a new one
replaces the old one. Anyone in the same network can watch, there is no password.

The stream has the size of the images on the topic (camera_driver: 640x360).
"""
import socket

import cv2
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image


class VlcStreamer(Node):
    def __init__(self):
        super().__init__('vlc_streamer')
        self.p = {prm.name: prm.value for prm in self.declare_parameters('', [
            ('topic', '/camera/image_raw'),
            ('port', 8888),
            ('fps', 10.0),                  # rate of the topic, only used for the time stamps
            ('bitrate_kbps', 1000),
        ])}
        self.viewer, self.image_sub, self.writer = None, None, None
        self.server = socket.create_server(('', self.p['port']), backlog=1)
        self.server.setblocking(False)
        self.create_timer(0.5, self.check_viewer)
        self.get_logger().info(f'vlc_streamer ready: tcp://<PI-IP>:{self.p["port"]}')

    def check_viewer(self):
        try:
            viewer, address = self.server.accept()
        except BlockingIOError:
            if self.viewer is not None and self.viewer_gone():
                self.stop_stream()
                self.get_logger().info('viewer disconnected, paused')
            return
        self.stop_stream()
        viewer.setblocking(True)            # GStreamer writes to it
        self.viewer = viewer
        self.image_sub = self.create_subscription(
            Image, self.p['topic'], self.on_image, QoSProfile(depth=1))
        self.get_logger().info(f'viewer {address[0]} connected, streaming')

    def viewer_gone(self):
        try:
            return self.viewer.recv(1024, socket.MSG_DONTWAIT) == b''
        except BlockingIOError:
            return False
        except OSError:
            return True

    def open_writer(self, width, height):
        p = self.p
        # x264enc: 21 % of a core on the Pi 4. v4l2h264enc (hardware) needs 12 %, but hung in release()
        writer = cv2.VideoWriter(
            'appsrc ! queue leaky=downstream max-size-buffers=2 ! videoconvert ! video/x-raw,format=I420 ! '
            'x264enc tune=zerolatency speed-preset=ultrafast threads=1 '
            f'bitrate={p["bitrate_kbps"]} key-int-max={int(2 * p["fps"])} ! '
            'h264parse config-interval=-1 ! mpegtsmux ! '
            f'fdsink fd={self.viewer.fileno()} sync=false',
            cv2.CAP_GSTREAMER, 0, p['fps'], (width, height), True)
        if not writer.isOpened():
            raise RuntimeError('GStreamer pipeline could not be opened')
        return writer

    def on_image(self, msg):
        if self.viewer is None:
            return
        if self.writer is None:
            self.writer = self.open_writer(msg.width, msg.height)
        self.writer.write(np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3))

    def stop_stream(self):
        if self.viewer is None:
            return
        self.destroy_subscription(self.image_sub)
        try:
            self.viewer.shutdown(socket.SHUT_RDWR)      # ends a blocked write, release() would wait for it
        except OSError:
            pass                                        # already disconnected
        if self.writer is not None:
            self.writer.release()
        self.viewer.close()
        self.viewer, self.image_sub, self.writer = None, None, None

    def destroy_node(self):
        self.stop_stream()
        self.server.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VlcStreamer()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
