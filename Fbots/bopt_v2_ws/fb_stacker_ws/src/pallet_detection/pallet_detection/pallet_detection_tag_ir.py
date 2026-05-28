import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np
import apriltag
 
camera_matrix = np.array([[901.87343598,   0.         ,585.59313878],
 [  0.         ,899.76742901, 360.86771091],
 [  0.           ,0.           ,1.        ]], dtype='double')  # Use your values here
dist_coeffs = np.array([[ 0.05636822,  0.15161657, -0.00433736, -0.03269627, -0.37674248]]) # Assumes no lens distortion

# Real-life coordinates of the AprilTag corners in the tag's coordinate system
tag_size = 0.076  # The size of the tag's side in some real-life unit, e.g., meters
object_pts = np.array([[-tag_size / 2, -tag_size / 2, 0],
                       [tag_size / 2, -tag_size / 2, 0],
                       [tag_size / 2, tag_size / 2, 0],
                       [-tag_size / 2, tag_size / 2, 0]], dtype='double')

# Define 3D points for drawing the axes (choose length of axes as you wish)
axis_pts = np.float32([[tag_size / 1.5, 0, 0],
                       [0, tag_size / 1.5, 0],
                       [0, 0, tag_size / 1.5]])



class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            # '/camera/infra1/image_rect_raw',
            self.image_callback,
            10)
        self.m_offset = None
        self.tag_found = False
        self.no_tag_found = False
        self.check_counter = 0 
        self.angular_offset = 0.0
        self.roi = np.array([[496, 332], [889, 332], [965, 720], [410, 720]], dtype=np.int32)


    def click_event(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            print(f'x = {x}, y = {y}')

            # # Optional: Display the coordinates on the image itself
            # font = cv2.FONT_HERSHEY_SIMPLEX
            # cv2.putText(img, f'({x}, {y})', (x, y), font, 0.5, (255, 0, 0), 2)
            # cv2.imshow('image', img)

    def image_callback(self, msg):

        if self.check_counter > 4:
            self.no_pallet_found = True      
        self.check_counter += 1     

        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        mask = np.zeros(frame.shape[:2], dtype=np.uint8)
        cv2.fillPoly(mask, [self.roi], 255)


        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        options=apriltag.DetectorOptions(families='tag36h11')
        detector=apriltag.Detector(options)
        
        detections = detector.detect(gray)

        # if len(detections) > 0:
        #     self.tag_found = True

        tag_distance=[]
        for detection in detections:
            # print(detection)
            
            img_pts = detection.corners.astype('float32')
                # Estimate pose
            success, rvec, tvec = cv2.solvePnP(object_pts, img_pts, camera_matrix, dist_coeffs)
            # print("rvec----->")
            # print(rvec)
            # print("tvec-->>")
            # print(tvec)
            rotation_matrix, _ = cv2.Rodrigues(rvec)

                # calculate rotation angles
            sy = np.sqrt(rotation_matrix[0,0] * rotation_matrix[0,0] +  rotation_matrix[1,0] * rotation_matrix[1,0])
            singular = sy < 1e-6

            if not singular:
                x = np.arctan2(rotation_matrix[2,1] , rotation_matrix[2,2])
                y = np.arctan2(-rotation_matrix[2,0], sy)
                z = np.arctan2(rotation_matrix[1,0], rotation_matrix[0,0])
            else:
                x = np.arctan2(-rotation_matrix[1,2], rotation_matrix[1,1])
                y = np.arctan2(-rotation_matrix[2,0], sy)
                z = 0

            #     # convert rotation angles from radians to degrees
            x, y, z = np.rad2deg([x, y, z])
            # print("--------angles----------")
            # print(x," ",y - 0.08," ",90-z)

            self.angular_offset = np.deg2rad(y) - 0.08

            if success:
                    # Project 3D points onto frame plane
                img_pts, _ = cv2.projectPoints(axis_pts, rvec, tvec, camera_matrix, dist_coeffs)
                    
                (ptA, ptB, ptC, ptD) = detection.corners
                ptB = (int(ptB[0]), int(ptB[1]))
                ptC = (int(ptC[0]), int(ptC[1]))
                ptD = (int(ptD[0]), int(ptD[1]))
                ptA = (int(ptA[0]), int(ptA[1]))

                    # draw the bounding box of the AprilTag detection
                cv2.line(frame, ptA, ptB, (0, 255, 0), 2)
                cv2.line(frame, ptB, ptC, (0, 255, 0), 2)
                cv2.line(frame, ptC, ptD, (0, 255, 0), 2)
                cv2.line(frame, ptD, ptA, (0, 255, 0), 2)

                    # draw the center (x, y)-coordinates of the AprilTag
                cX,cY = (int(detection.center[0]), int(detection.center[1]))
                print(cX, cY)
                print(mask[cY][cX])
                if mask[cY][cX] == 255:
                    px_offset = 648 - cX
                    self.m_offset = px_offset * (16.5/76)* 0.01# to be edited
                    self.tag_found = True

                corner1=(cX,cY)
                img_pts = img_pts.reshape(-1, 2).astype(int)
                # print(img_pts)
                cv2.line(frame, corner1, tuple(img_pts[0]), (255, 0, 0), 3)  # x-axis in blue
                cv2.line(frame, corner1, tuple(img_pts[1]), (0, 255, 0), 3)  # y-axis in green
                cv2.line(frame, corner1, tuple(img_pts[2]), (0, 0, 255), 3)  # z-axis in red
                distance = np.linalg.norm(tvec)
                # angl=abs(x)
                # ang=np.deg2rad(angl)
                # distan=distance*np.cos(ang)
                tag_distance.append(distance)

                # print(distan)

                   
               

        tag_distance.clear()
            # Display the frame
        # cv2.imshow('Image with Pose', mask)  
        # cv2.imshow("Received Image", frame)
        # cv2.waitKey(1)


def main(args=None):

    rclpy.init(args=args)

    image_subscriber = ImageSubscriber()
    while rclpy.ok() and not image_subscriber.tag_found:# and not image_subscriber.no_tag_found:
        rclpy.spin_once(image_subscriber)
        # if image_subscriber.m_offset is not None:
        #     print(image_subscriber.m_offset)
        #     break
    m_offset = image_subscriber.m_offset
    print('fetched_m_offset', m_offset)
    print('fetched_angular_offset', image_subscriber.angular_offset)

    image_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()