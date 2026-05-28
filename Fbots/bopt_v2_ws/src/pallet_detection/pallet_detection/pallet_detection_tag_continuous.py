import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np
import apriltag

# Camera matrix and distortion coefficients should be calibrated to your specific camera
camera_matrix = np.array([[901.87343598,   0.         ,585.59313878],
                          [0.           ,899.76742901, 360.86771091],
                          [0.           ,0.           ,1.        ]], dtype='double')
dist_coeffs = np.array([[0.05636822,  0.15161657, -0.00433736, -0.03269627, -0.37674248]])

tag_size = 0.076  # Meter
object_pts = np.array([[-tag_size / 2, -tag_size / 2, 0],
                       [tag_size / 2, -tag_size / 2, 0],
                       [tag_size / 2, tag_size / 2, 0],
                       [-tag_size / 2, tag_size / 2, 0]], dtype='double')
axis_pts = np.float32([[tag_size / 1.5, 0, 0],
                       [0, tag_size / 1.5, 0],
                       [0, 0, tag_size / 1.5]])

class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(Image, '/camera/color/image_raw', self.image_callback, 10)
        self.publisher = self.create_publisher(Bool, '/pallet_detected', 10)
        self.roi = np.array([[496, 400], [889, 400], [965, 720], [410, 720]], dtype=np.int32)
        self.frame_count = 0

    def image_callback(self, msg):
        self.frame_count += 1
        if self.frame_count % 1 == 0:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            mask = np.zeros(frame.shape[:2], dtype=np.uint8)
            cv2.fillPoly(mask, [self.roi], 255)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            options = apriltag.DetectorOptions(families='tag36h11')
            detector = apriltag.Detector(options)
            detections = detector.detect(gray)
            tag_found = False

            for detection in detections:
                img_pts = detection.corners.astype('float32')
                success, rvec, tvec = cv2.solvePnP(object_pts, img_pts, camera_matrix, dist_coeffs)
                if success:
                    (cX, cY) = (int(detection.center[0]), int(detection.center[1]))
                    if mask[cY, cX] == 255:  # Check if the center is within the ROI
                        tag_found = True
                        break

            self.publisher.publish(Bool(data=tag_found))
            if self.frame_count >= 30:
                self.frame_count = 0

def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ImageSubscriber()
    rclpy.spin(image_subscriber)
    image_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
