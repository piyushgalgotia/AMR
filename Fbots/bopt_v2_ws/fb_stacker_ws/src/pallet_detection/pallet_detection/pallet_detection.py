from matplotlib import pyplot as plt
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from yolox.data.datasets import COCO_CLASSES
import torch
from yolox.data.data_augment import ValTransform
from yolox.utils import fuse_model, get_model_info, postprocess, vis
import time
import os
from yolox.exp import get_exp
from loguru import logger
# from std_msgs.msg import Point
import os

ws_path = os.getenv('WS_PATH')


IMAGE_EXT = [".jpg", ".jpeg", ".webp", ".bmp", ".png"]


class Predictor(object):
    def __init__(
        self,
        model,
        exp,
        cls_names=COCO_CLASSES,
        trt_file=None,
        decoder=None,
        device="cpu",
        fp16=False,
        legacy=False,
    ):
        self.model = model
        self.cls_names = cls_names
        self.decoder = decoder

        self.num_classes = exp.num_classes
        self.confthre = exp.test_conf
        self.nmsthre = exp.nmsthre
        self.test_size = exp.test_size
        self.device = device
        self.fp16 = fp16
        self.preproc = ValTransform(legacy=legacy)
        if trt_file is not None:
            from torch2trt import TRTModule

            model_trt = TRTModule()
            model_trt.load_state_dict(torch.load(trt_file))

            x = torch.ones(1, 3, exp.test_size[0], exp.test_size[1]).cuda()
            self.model(x)
            self.model = model_trt



    def inference(self, img):
        img_info = {"id": 0}
        if isinstance(img, str):
            img_info["file_name"] = os.path.basename(img)
            img = cv2.imread(img)
        else:
            img_info["file_name"] = None

        height, width = img.shape[:2]
        img_info["height"] = height
        img_info["width"] = width
        img_info["raw_img"] = img

        ratio = min(self.test_size[0] / img.shape[0], self.test_size[1] / img.shape[1])
        img_info["ratio"] = ratio

        img, _ = self.preproc(img, None, self.test_size)
        img = torch.from_numpy(img).unsqueeze(0)
        img = img.float()
        if self.device == "gpu":
            img = img.cuda()
            if self.fp16:
                img = img.half()  # to FP16



        with torch.no_grad():
            t0 = time.time()
            outputs = self.model(img)
            if self.decoder is not None:
                outputs = self.decoder(outputs, dtype=outputs.type())
            outputs = postprocess(
                outputs, self.num_classes, self.confthre,
                self.nmsthre, class_agnostic=True
            )
            logger.info("Infer time: {:.4f}s".format(time.time() - t0))

        return outputs, img_info

    def visual(self, output, img_info, cls_conf=0.35):
        ratio = img_info["ratio"]
        img = img_info["raw_img"]
        if output is None:
            return img
        output = output.cpu()

        bboxes = output[:, 0:4]
        # preprocessing: resize
        bboxes /= ratio

        cls = output[:, 6]
        scores = output[:, 4] * output[:, 5]

        vis_res = vis(img, bboxes, scores, cls, cls_conf, self.cls_names)
        return vis_res




class ImageSubscriber(Node):

    def __init__(self):
        super().__init__('image_subscriber')
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image,
            '/camera/infra1/image_rect_raw',
            self.listener_callback,
            10)
        self.depth_subscription = self.create_subscription(
            Image,
            '/camera/depth/image_rect_raw',
            self.depth_listener_callback,
            10)
        self.latest_depth_image = None
        # self.publisher_ = self.create_publisher(Point, 'pallet_midpoint', 10)
        self.exp = get_exp(ws_path + 'src/pallet_detection/pallet_detection/yolox_s.py', None)
        self.model = self.exp.get_model()
        logger.info("Model Summary: {}".format(get_model_info(self.model, self.exp.test_size)))
        self.model.eval()
        ckpt_file = ws_path + 'src/pallet_detection/pallet_detection/yolox_s_best_ckpt_only_pallet.pth'
        # ckpt_file = ws_path + 'src/pallet_detection/pallet_detection/yolox_s_best_ckpt_pallet_void.pth'

        ckpt = torch.load(ckpt_file, map_location="cpu")
        # load the model state dict
        self.model.load_state_dict(ckpt["model"])
        logger.info("loaded checkpoint done.")

        self.predictor = Predictor(self.model, self.exp, COCO_CLASSES, None, None, "cpu", False, False)
        self.roi = np.array([[454, 466], [847, 466], [923, 604], [368, 604]], dtype=np.int32)

        plt.ion()  # Turn on interactive mode
        self.fig, self.ax = plt.subplots(figsize=(10, 6))
        self.line, = self.ax.plot([]) 
        self.m_offset = None
        self.pallet_found = False
        self.no_pallet_found = False
        self.check_counter = 0 
    
    # @property
    def m_offset(self):
        # Assume you store m_offset as an attribute of the class
        return self.m_offset


    def depth_listener_callback(self, msg):
        self.latest_depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')

        # # calculate the y coordinate of the middle line
        # roi_center_y = int((self.roi[0][1] + self.roi[2][1]) / 2)
        
        # # extract the depth values on the middle line
        # depth_values = self.latest_depth_image[roi_center_y, :]
        
        # # update the y data of the line object
        # self.line.set_ydata(depth_values)
        
        # # adjust the x-axis to fit all the data
        # self.line.set_xdata(range(len(depth_values)))

        # # rescale the plot
        # self.ax.relim()
        # self.ax.autoscale_view()

        # # Update the plot
        # plt.draw()
        # plt.pause(0.01)

    def listener_callback(self, msg):
        if self.check_counter > 4:
            self.no_pallet_found = True      
        self.check_counter += 1      
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        frame = cv_image
        mask = np.zeros(cv_image.shape[:2], dtype=np.uint8)
        cv2.fillPoly(mask, [self.roi], 255)
        outputs, img_info = self.predictor.inference(frame)
        new_bboxes = []
        # result_frame = self.predictor.visual(outputs[0], img_info, 0.25)

        if outputs[0] is not None:
            bboxes = outputs[0][:, 0:4]
            bboxes /= img_info["ratio"]

            scores = outputs[0][:, 4] * outputs[0][:, 5]  # Confidence scores
            for i, (bbox, score) in enumerate(zip(bboxes, scores)):
                # print(score)
                if score > 0.01:  # If confidence score is greater than 0.3
                    if self.latest_depth_image is not None:
                        mid_x = int((bbox[0] + bbox[2]) / 2.0)
                        mid_y = int((bbox[1] + bbox[3]) / 2.0)
                        # print(mid_x, mid_y)
                        # print(mask[mid_x][720-mid_y])

                        # cv2.imshow('mask', mask)

                        if mask[mid_y][mid_x] == 255:
                            if (0 <= mid_x < self.latest_depth_image.shape[1] and 0 <= mid_y < self.latest_depth_image.shape[0]):
                                distance = self.latest_depth_image[mid_y, mid_x]
                                if np.isnan(distance):
                                    print("Distance to midpoint is NaN")
                                elif np.isinf(distance):
                                    print("Distance to midpoint is infinite")
                                else:
                                    print(f"Distance to midpoint: {distance} m")
                            cv2.rectangle(frame, (int(bbox[0]), int(bbox[1])), (int(bbox[2]), int(bbox[3])), (255, 0, 0), 2)
                            px_offset = 640 - mid_x
                            self.m_offset = px_offset * (16.5/76)* 0.01
                            print(self.m_offset, score)
                            self.pallet_found = True
                            


        # outputs[0] = torch.tensor(np.array(new_bboxes)).to(self.device)
        # roi_vis = self.roi.reshape((-1, 1, 2))  # reshaping for polylines function
        # result_frame = cv2.polylines(result_frame, [roi_vis], True, (0, 255, 0), thickness=2)
        # cv2.imshow('pred_image', frame)
        # cv2.waitKey(1)
    
def main(args=None):
    rclpy.init(args=args)

    image_subscriber = ImageSubscriber()
    while rclpy.ok() and not image_subscriber.pallet_found and not image_subscriber.no_pallet_found:
        rclpy.spin_once(image_subscriber)
        # if image_subscriber.m_offset is not None:
        #     print(image_subscriber.m_offset)
        #     break
    m_offset = image_subscriber.m_offset
    print('fetched_m_offset', m_offset)
    # rclpy.spin(image_subscriber)

    image_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


