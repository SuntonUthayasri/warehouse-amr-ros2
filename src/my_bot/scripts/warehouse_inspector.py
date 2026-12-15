#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np


class WarehouseInspector(Node):
    def __init__(self):
        super().__init__('warehouse_inspector')
        self.declare_parameter('target_color', 'NONE')
        self.target_color = self.get_parameter('target_color').get_parameter_value().string_value.upper()

        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.order_sub = self.create_subscription(String, '/warehouse/order', self.order_callback, 10)
        self.debug_pub = self.create_publisher(Image, '/camera/debug_image', 10)
        self.status_pub = self.create_publisher(String, '/warehouse/status', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.tag_dict = {
            0: np.array([[0,0,0,0,0,0,0,0],[0,1,1,0,1,0,1,0],[0,1,0,1,0,1,1,0],[0,0,1,1,1,0,0,0],
                         [0,1,0,0,1,1,0,0],[0,1,1,0,0,1,1,0],[0,0,1,1,0,1,0,0],[0,0,0,0,0,0,0,0]], dtype=np.uint8),
            1: np.array([[0,0,0,0,0,0,0,0],[0,0,1,1,0,1,1,0],[0,1,1,0,1,0,0,0],[0,1,0,1,1,1,0,0],
                         [0,0,1,0,0,1,1,0],[0,1,0,1,0,0,1,0],[0,1,1,0,1,1,0,0],[0,0,0,0,0,0,0,0]], dtype=np.uint8),
            2: np.array([[0,0,0,0,0,0,0,0],[0,1,0,1,1,0,1,0],[0,0,1,1,0,1,1,0],[0,1,1,0,1,0,0,0],
                         [0,1,0,0,1,1,1,0],[0,0,1,1,0,0,1,0],[0,1,0,1,0,1,0,0],[0,0,0,0,0,0,0,0]], dtype=np.uint8),
        }

        self.state = 'IDLE' if self.target_color == 'NONE' else 'SEARCHING'
        self.backoff_ticks = 0
        self.pick_ticks = 0
        self.get_logger().info('Warehouse Order Dispatcher ready! Send RED, GREEN, or BLUE on /warehouse/order.')

    def order_callback(self, msg):
        cmd = msg.data.strip().upper()
        if cmd in ('PURPLE', 'GREEN', 'BLUE'):
            self.get_logger().info(f'NEW ORDER RECEIVED: Fetch {cmd} pallet!')
            # Back up first if currently parked close to a previous pallet
            if self.state in ('DOCKED', 'PICKING'):
                self.backoff_ticks = 12
                self.state = 'BACKING_UP'
            else:
                self.state = 'SEARCHING'
            self.target_color = cmd
        elif cmd == 'STOP':
            self.target_color = 'NONE'
            self.state = 'IDLE'
            self.cmd_pub.publish(Twist())
            self.get_logger().info('Order cancelled. Robot IDLE.')

    def order_points(self, pts):
        rect = np.zeros((4, 2), dtype="float32")
        s = pts.sum(axis=1)
        rect[0], rect[2] = pts[np.argmin(s)], pts[np.argmax(s)]
        diff = np.diff(pts, axis=1)
        rect[1], rect[3] = pts[np.argmin(diff)], pts[np.argmax(diff)]
        return rect

    def decode_tag_roi(self, gray_roi):
        _, thresh = cv2.threshold(gray_roi, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, None
        largest = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest) < 200:
            return None, None
        approx = cv2.approxPolyDP(largest, 0.04 * cv2.arcLength(largest, True), True)
        if len(approx) != 4:
            return None, None
        pts = self.order_points(approx.reshape(4, 2).astype("float32"))
        M = cv2.getPerspectiveTransform(pts, np.array([[0,0],[159,0],[159,159],[0,159]], dtype="float32"))
        warped = cv2.warpPerspective(gray_roi, M, (160, 160))
        sampled = np.array([[1 if np.mean(warped[r*20+5:(r+1)*20-5, c*20+5:(c+1)*20-5]) > 127 else 0
                             for c in range(8)] for r in range(8)], dtype=np.uint8)
        best_id, best_score = None, 0
        for tag_id, ref in self.tag_dict.items():
            score = np.sum(sampled == ref)
            if score > best_score:
                best_id, best_score = tag_id, score
        return (best_id, np.linalg.norm(pts[1] - pts[0])) if best_score >= 52 else (None, None)

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        debug = frame.copy()
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h, w, _ = frame.shape

        color_ranges = {
            'PURPLE': [((136, 70, 50), (168, 255, 255))],
            'GREEN': [((40, 80, 60), (85, 255, 255))],
            'BLUE':  [((100, 110, 60), (135, 255, 255))],
        }
        draw_colors = {'PURPLE': (220, 0, 180), 'GREEN': (0, 255, 0), 'BLUE': (255, 120, 0)}
        detections = {}

        for cname, bounds in color_ranges.items():
            mask = np.zeros((h, w), dtype=np.uint8)
            for low, high in bounds:
                mask |= cv2.inRange(hsv, np.array(low), np.array(high))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) < 600:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            roi_gray = cv2.cvtColor(frame[max(0, y):min(h, y+bh), max(0, x):min(w, x+bw)], cv2.COLOR_BGR2GRAY)
            tag_id, tag_w = self.decode_tag_roi(roi_gray)
            detections[cname] = {'cx': x + bw // 2, 'bw': bw, 'tag_id': tag_id}
            label = f'{cname}' + (f' | Tag #{tag_id}' if tag_id is not None else '')
            cv2.rectangle(debug, (x, y), (x + bw, y + bh), draw_colors[cname], 2)
            cv2.putText(debug, label, (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, draw_colors[cname], 2)

        # Overlay current order & state banner on debug image
        cv2.putText(debug, f'ORDER: {self.target_color} | STATE: {self.state}', (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)

        twist = Twist()
        if self.state == 'BACKING_UP':
            twist.linear.x = -0.22
            self.backoff_ticks -= 1
            if self.backoff_ticks <= 0:
                self.state = 'SEARCHING'

        elif self.state in ('SEARCHING', 'DOCKING'):
            if self.target_color in detections:
                self.state = 'DOCKING'
                target = detections[self.target_color]
                err_x = (w / 2.0) - target['cx']
                if target['bw'] >= 235:
                    self.state = 'PICKING'
                    self.pick_ticks = 15
                    self.get_logger().info(f'DOCKED at {self.target_color} (Tag #{target["tag_id"]}) -> Arm picking goods...')
                else:
                    twist.angular.z = float(np.clip(0.004 * err_x, -0.6, 0.6))
                    if abs(err_x) < 120:
                        twist.linear.x = 0.22
            else:
                self.state = 'SEARCHING'
                twist.angular.z = 0.35

        elif self.state == 'PICKING':
            self.pick_ticks -= 1
            if self.pick_ticks <= 0:
                self.state = 'DOCKED'
                msg_out = String()
                msg_out.data = f'PICKED_{self.target_color}'
                self.status_pub.publish(msg_out)
                self.get_logger().info(f'GOODS PICKED from {self.target_color} pallet! Waiting for next order...')

        self.cmd_pub.publish(twist)
        debug_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        debug_msg.header = msg.header
        self.debug_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = WarehouseInspector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
