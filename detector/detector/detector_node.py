#!/usr/bin/env python3

import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from ultralytics import YOLO

PERSON_CLASS_ID = 0


def image_msg_to_bgr(msg: Image) -> np.ndarray:

    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}
    if msg.encoding not in channels:
        raise ValueError(f'Unsupported image encoding: {msg.encoding}')
    c = channels[msg.encoding]
    buf = np.frombuffer(msg.data, dtype=np.uint8)

    img = buf.reshape(msg.height, msg.step)[
        :, :msg.width * c].reshape(msg.height, msg.width, c)
    if msg.encoding == 'rgb8':
        img = img[:, :, ::-1]
    elif msg.encoding == 'rgba8':
        img = img[:, :, 2::-1]
    elif msg.encoding == 'bgra8':
        img = img[:, :, :3]
    elif msg.encoding == 'mono8':
        img = np.repeat(img, 3, axis=2)
    return np.ascontiguousarray(img)


def bgr_to_image_msg(img: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = img.shape[:2]
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = img.tobytes()
    return msg


class PersonDetector(Node):

    def __init__(self):
        super().__init__('person_detector')

        self.declare_parameter('image_topic', '/rgbd_camera/image')
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('model', 'yolov8n.pt')
        self.declare_parameter('conf_threshold', 0.4)
        self.declare_parameter('max_rate', 4.0)
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('publish_debug_image', True)

        image_topic = self.get_parameter('image_topic').value
        det_topic = self.get_parameter('detections_topic').value
        model_name = self.get_parameter('model').value
        self.conf = float(self.get_parameter('conf_threshold').value)
        rate = float(self.get_parameter('max_rate').value)
        self.min_period = 1.0 / rate if rate > 0 else 0.0
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.debug = bool(self.get_parameter('publish_debug_image').value)

        self.get_logger().info(f'Loading model {model_name} ...')
        self.model = YOLO(model_name)

        self.model.predict(np.zeros((240, 320, 3), dtype=np.uint8),
                           imgsz=self.imgsz, verbose=False)
        self.get_logger().info('Model loaded.')

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.sub = self.create_subscription(
            Image, image_topic, self.image_cb, qos)
        self.pub = self.create_publisher(Detection2DArray, det_topic, 10)
        self.dbg_pub = self.create_publisher(
            Image, det_topic + '/image', 1) if self.debug else None

        self.last_proc_wall = 0.0
        self.frames = 0
        self.total_time = 0.0
        self.get_logger().info(
            f'Listening on {image_topic}, publishing {det_topic} '
            f'(conf > {self.conf}, max {rate} Hz)')

    def image_cb(self, msg: Image):

        now = time.monotonic()
        if now - self.last_proc_wall < self.min_period:
            return
        self.last_proc_wall = now

        try:
            img = image_msg_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return

        t0 = time.monotonic()
        results = self.model.predict(img, imgsz=self.imgsz, conf=self.conf,
                                     classes=[PERSON_CLASS_ID], verbose=False)
        dt = time.monotonic() - t0
        self.frames += 1
        self.total_time += dt
        if self.frames % 50 == 0:
            self.get_logger().info(
                f'avg inference {1000.0 * self.total_time / self.frames:.1f} ms/frame')

        out = Detection2DArray()
        out.header = msg.header

        boxes = results[0].boxes
        for xyxy, score, cls in zip(boxes.xyxy.cpu().numpy(),
                                    boxes.conf.cpu().numpy(),
                                    boxes.cls.cpu().numpy()):
            if int(cls) != PERSON_CLASS_ID or float(score) < self.conf:
                continue
            x1, y1, x2, y2 = [float(v) for v in xyxy]
            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x = 0.5 * (x1 + x2)
            det.bbox.center.position.y = 0.5 * (y1 + y2)
            det.bbox.center.theta = 0.0
            det.bbox.size_x = x2 - x1
            det.bbox.size_y = y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = 'person'
            hyp.hypothesis.score = float(score)
            det.results.append(hyp)
            out.detections.append(det)

        self.pub.publish(out)
        if out.detections:
            self.get_logger().info(
                f'{len(out.detections)} person(s): ' +
                ', '.join(
                    f'{d.results[0].hypothesis.score:.2f}' for d in out.detections),
                throttle_duration_sec=1.0)

        if self.dbg_pub is not None:
            annotated = results[0].plot()
            self.dbg_pub.publish(bgr_to_image_msg(annotated, msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
