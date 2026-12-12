#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from custom_interfaces.srv import WeedCoordinate
from ultralytics import YOLO
from .oak_weed_detector import OAKWeedDetector
import time
import cv2
import os


class WeedDetection(Node): 
    def __init__(self):
        super().__init__("weed_detection") 
        self.weed_coordinate = []
        self.weed_type = []
        self.WEED = False
        self.timer_ = None
        self.state_subscriber_ = self.create_subscription(String, "Robot_State",self.callback_state,10)
        self.detect_weed_status_update_client_ = self.create_client(SetBool,"detect_weed_status_update")
        self.weed_coordinate_server_ = self.create_service(WeedCoordinate,"weed_coordinate",self.weed_coordinate_service_callback)
        self.detector = OAKWeedDetector(
            confidence_threshold=0.70,
            target_class_name=None
        )
        self.detector.camera_setup()
        self.get_logger().info("OAK camera is ready")
        


        

    def callback_state(self, msg: String):
        if msg.data == "Scanning":
            self.get_logger().info("Scanning Started")
            self.scan = True
            if self.timer_ is None:
                self.timer_ = self.create_timer(1.0, self.detect_weed)

        else:
            self.get_logger().info(msg.data)
            self.scan = False
            if self.timer_ is not None:
                self.timer_.cancel()
                self.destroy_timer(self.timer_)
                self.timer_ = None
    
    
    

    
    
    def camera_takepic(self):
        frame = self.detector.capture_image()
        return frame
    
    def detect_weed(self):
        frame = self.camera_takepic()
        if frame is not None:
            self.get_logger().info("Pic created")
        results = self.detector.detect_weed(frame)

        
        
        if results is not None:
            class_id, x_mm, y_mm, z_mm = results
            self.weed_type = self.detector.get_class_name(class_id)
            self.weed_coordinate = [x_mm,y_mm,z_mm]

            self.WEED = True
            self.timer_.cancel()
            self.call_weed_detect_status_update()
            self.get_logger().info(
                f"Detected: {self.weed_type}, "
                f"class ID: {class_id}, "
                f"X={x_mm:.1f} mm, "
                f"Y={y_mm:.1f} mm, "
                f"Z={z_mm:.1f} mm")
        else:
            self.WEED = False
            self.get_logger().info("No Weed on sight!")

    def call_weed_detect_status_update(self):
        request = SetBool.Request()
        request.data = self.WEED
        future = self.detect_weed_status_update_client_.call_async(request)
        future.add_done_callback(self.callback_call_weed_detect_status_update)
    
    def callback_call_weed_detect_status_update(self,future):
        response = future.result()
        if response.success is True:
            self.get_logger().info(response.message)
        else:
            self.get_logger().info(response.message)


    def weed_coordinate_service_callback(self, request: WeedCoordinate.Request, response: WeedCoordinate.Response):
        response.x = float(self.weed_coordinate[0])
        response.y = float(self.weed_coordinate[1])
        response.z = float(self.weed_coordinate[2])
        response.weed = self.weed_type
        return response





def main(args=None):
    rclpy.init(args=args)
    node = WeedDetection() 
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
