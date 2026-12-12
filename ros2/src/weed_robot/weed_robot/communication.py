#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from custom_interfaces.srv import WeedCoordinate
from custom_interfaces.srv import UpdateStatus
import serial
import threading
import queue



class Communication(Node): 
    def __init__(self):
        super().__init__("communication") 
        self.ser = serial.Serial('/dev/ttyS0', 115200)
        self.weed_cordinate = []
        self.weed_type = []
        self.robot_status_subscriber_ = self.create_subscription(String,"Robot_State", self.robot_status_callback, 10)
        self.weed_coordinate_client_ = self.create_client(WeedCoordinate,"weed_coordinate")
        self.update_robot_status_client_ = self.create_client(UpdateStatus,"communication_status_update")
        self.message_queue_ = queue.Queue()
        self.serial_thread = threading.Thread(target = self.serial_receive_loop, daemon=True)
        self.serial_thread.start()
        self.timer_ = self.create_timer(0.1,self.process_message_queue)



    def robot_status_callback(self, msg: String):
        self.get_logger().info(msg.data)
        if msg.data == "Detected":
            self.call_weed_coordinate()
        else:
            self.uart_transmit(msg.data)


        


    def call_weed_coordinate(self):
        request = WeedCoordinate.Request()
        future = self.weed_coordinate_client_.call_async(request)
        future.add_done_callback(self.callback_call_weed_coordinate)

    def callback_call_weed_coordinate(self,future):
        response = future.result()
        self.weed_cordinate = [response.x, response.y, response.z]
        self.weed_type = response.weed
        self.get_logger().info(f"Detected {self.weed_cordinate[0]} {self.weed_cordinate[1]} {self.weed_cordinate[2]} {self.weed_type}")
        self.uart_transmit(f"Detected {self.weed_type} {int(self.weed_cordinate[0]*100)} {int(self.weed_cordinate[1]*100)} {int(self.weed_cordinate[2]*100)}")




    def call_update_robot_status(self,new_status: str):
        request = UpdateStatus.Request()
        request.status = new_status
        future = self.update_robot_status_client_.call_async(request)
        future.add_done_callback(self.callback_call_robot_status_client_)
    
    def callback_call_robot_status_client_(self,future):
        response = future.result()
        if(response.success):
            self.get_logger().info("Robot Status Updated successfully")
        else:
            self.get_logger().error("Robot State Update Failed") 



    def serial_receive_loop(self):
        while rclpy.ok():
            #if self.ser.in_waiting > 0:
            line = self.ser.readline().decode().strip()
            self.handle_stm32_message(line)

    def handle_stm32_message(self,msg: str):
        self.get_logger().error(msg)
        if(msg == "Coordinates Received"):
            new_status = "Actuating"
            self.message_queue_.put(new_status)

        elif(msg == "ACTUATION DONE"):
            new_status = "Treating"
            self.message_queue_.put(new_status)

        
        



    def process_message_queue(self):
        while not self.message_queue_.empty():
            msg = self.message_queue_.get()
            self.call_update_robot_status(msg)


        



    def uart_transmit(self,msg):
        
        msg_b = (msg + "\r\n").encode("ascii")
        written = self.ser.write(msg_b)
        self.ser.flush()

        self.get_logger().warn(
        f"UART TX: {msg_b!r}, bytes written: {written}")





def main(args=None):
    rclpy.init(args=args)
    node = Communication() 
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
