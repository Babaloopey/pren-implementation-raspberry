"""camera_driver: Pi Camera Module 3 -> /camera/image_raw (sensor_msgs/Image, bgr8).

Publishes 640x360: both detectors shrink every image to 640 px anyway, so larger images only cost
CPU time (conversion, copies between the nodes).

The camera is read with capture_width x capture_height, because that decides which part of the
sensor libcamera uses (measured on the Pi): up to 1600x900 only the middle 67 % of the image
(sensor mode 1536x864), from 1920x1080 the full field of view (2304x1296) that dfov_deg in
vision.yaml and the "bone is near" distances are based on. The image is scaled down while it is
still NV12, the colour conversion then only handles the small image.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class CameraDriver(Node):
    def __init__(self):
        super().__init__('camera_driver')
        self.publisher_ = self.create_publisher(Image, '/camera/image_raw', 10)
        self.bridge = CvBridge()

        params = self.declare_parameters('', [
            ('width', 640), ('height', 360),                    # published image
            ('fps', 10),
            ('capture_width', 1920), ('capture_height', 1080),  # read from the camera (field of view)
        ])
        p = {prm.name: prm.value for prm in params}

        # GStreamer-Pipeline für Pi Camera Module v3 (libcamera -> BGR für OpenCV).
        # appsink behält nur das neueste Bild, damit sich unter Last kein Rückstau bildet.
        gst_pipeline = (
            'libcamerasrc ! '
            f'video/x-raw,format=NV12,width={p["capture_width"]},height={p["capture_height"]},'
            f'framerate={p["fps"]}/1 ! '
            'videoscale ! '
            f'video/x-raw,width={p["width"]},height={p["height"]} ! '
            'videoconvert ! '
            'video/x-raw,format=BGR ! '
            'appsink drop=1 max-buffers=1 sync=false'
        )

        self.cap = cv2.VideoCapture(gst_pipeline, cv2.CAP_GSTREAMER)

        if not self.cap.isOpened():
            self.get_logger().error('GStreamer-Pipeline konnte nicht geöffnet werden!')

        # read() wartet auf das nächste Bild; der Timer läuft doppelt so schnell wie die Kamera,
        # damit ein fertiges Bild nicht liegen bleibt
        self.timer = self.create_timer(0.5 / p['fps'], self.timer_callback)
        self.get_logger().info(
            f'camera_driver (GStreamer) gestartet – publisht {p["width"]}x{p["height"]} mit '
            f'{p["fps"]} fps auf /camera/image_raw')

    def timer_callback(self):
        ret, frame = self.cap.read()
        if ret:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camera_frame'
            self.publisher_.publish(msg)
        else:
            self.get_logger().warn('Kein Frame von der Kamera erhalten.')

    def destroy_node(self):
        if self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()