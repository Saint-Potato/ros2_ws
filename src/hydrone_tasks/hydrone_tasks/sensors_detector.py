#! /usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from . import sensors_class as sc

class SensorsDetector(Node):
    def __init__(self):
        super().__init__('sensors_detector')
        
        self.mark = sc.Sensors()
        self.bridge_ = CvBridge()
        
        self.flag = False
        self.total_detected = 0
        self.flag_detection = False
        self.detections_to_flag = 5
        self.counter_false_detection = 0
        self.max_detections = 30
        
        # Publishers
        self.pub = self.create_publisher(String, '/sensor_detection', 10)
        self.pub_end = self.create_publisher(Bool, '/sensor_detection_finished', 10)
        
        # Subscribers
        self.create_subscription(Image, '/camera/image_raw', self.image_callback, 1)
        self.create_subscription(Bool, '/sensor_detector/activate', self.activate_sensor_detection, 1)
        
        self.get_logger().info("Sensors Detector Node Initialized")

    def activate_sensor_detection(self, msg):
        if msg.data:
            self.get_logger().info("Detection Enabled!")
            self.flag = True
        else:
            self.get_logger().info("Detection Disabled!")
            self.flag = False

    def image_callback(self, data):
        if self.flag:
            if self.total_detected < self.max_detections:
                try:
                    cvim = self.bridge_.imgmsg_to_cv2(data, "bgr8")
                except Exception as e:
                    self.get_logger().error(f"CV Bridge Error: {e}")
                    return

                # Crop image as in original code
                cvim = cvim[:,-400:-200]
                
                self.mark.setImage(cvim, 0.)
                
                # get reference frames
                R1, T1, success1, R2, T2, success2 = self.mark.getRefFrameSMarks()
                
                if (success1 and self.total_detected < self.max_detections and self.flag_detection):   
                    self.get_logger().info("BAD Sensor Detected!")              	
                    msg = String()
                    msg.data = "BAD"
                    self.pub.publish(msg)
                    self.total_detected += 1 

                if not success1:
                    self.counter_false_detection += 1
                else:
                    self.counter_false_detection = 0

                if (self.counter_false_detection >= self.detections_to_flag):
                    self.flag_detection = True                
                else:
                    self.flag_detection = False      
                
                # show
                # Note: cv2.imshow might not work well in headless environments or remote sessions
                # self.mark.show()
                # cv2.waitKey(30)
            else:
                msg = Bool()
                msg.data = True
                self.pub_end.publish(msg)
        else:
            cv2.destroyAllWindows()

def main(args=None):
    rclpy.init(args=args)
    node = SensorsDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
