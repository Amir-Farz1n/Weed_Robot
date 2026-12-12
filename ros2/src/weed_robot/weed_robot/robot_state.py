#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from custom_interfaces.srv import UpdateStatus
from enum import Enum
import time


class RobotManager(Node): 

    class RobotState(Enum):
        WAITING = "Waiting"
        SCANNING = "Scanning"
        DETECTED = "Detected"
        TREATING = "Treating"
        ACTUATING = "Actuating"

    def __init__(self):
        super().__init__("robot_state") 
        self.robot_state = self.RobotState.SCANNING.value
        self.robot_state_publisher = self.create_publisher(String,"Robot_State",10)
        self.weed_detect_status_update_server_ = self.create_service(SetBool,"detect_weed_status_update",self.callback_weed_detect_status_update)
        self.communication_update_status_server_= self.create_service(UpdateStatus,"communication_status_update",self.callback_communication_status_update)
        #time.sleep(5)
        self.publish_state()
        

    def publish_state(self):
        msg = String()
        msg.data = self.robot_state
        self.robot_state_publisher.publish(msg)

    def callback_weed_detect_status_update(self, request: SetBool.Request,response: SetBool.Response):
        if request.data is True:
            self.robot_state = self.RobotState.DETECTED.value
            self.publish_state()
            response.success = True
            response.message = "Robot State Chaneged Succesfully"
        else: 
            response.success = False
            response.message = "Robot State Chanege Faild"
        return response
    
    def callback_communication_status_update(self, request:UpdateStatus.Request, response:UpdateStatus.Response):
        self.get_logger().info("got the message! "+request._status)
        if request.status == "Actuating":
            self.robot_state = self.RobotState.ACTUATING.value
            self.publish_state()
            response.success = True
        elif request.status == "Treating":
            self.robot_state = self.RobotState.TREATING.value
            self.publish_state()
            response.success = True
        else:
            response.success = False
        return response





def main(args=None):
    rclpy.init(args=args)
    node = RobotManager() 
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
