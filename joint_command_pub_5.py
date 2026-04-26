#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
import math

class JointCommandPublisher5(Node):

	def __init__(self):
    	super().__init__('joint_command_pub_5')
    	self.publisher_ = self.create_publisher(Float32MultiArray, '/joint_commands', 10)

	def run(self):
    	while rclpy.ok():
        	try:
            	raw = input("Ingresa 4 angulos en grados separados por espacios: ")
            	vals = [float(x) for x in raw.strip().split()]
            	if len(vals) != 4:
                	print("Dije 4 angulos >:c ")
                	continue
        	except Exception:
            	print("Invalid input")
            	continue

        	msg = Float32MultiArray()
        	msg.data = vals
        	self.publisher_.publish(msg)
        	self.get_logger().info(f'Enviado: {vals}')


def main(args=None):
	rclpy.init(args=args)
	node = JointCommandPublisher5()
	try:
    	node.run()
	except KeyboardInterrupt:
    	pass
	node.destroy_node()
	rclpy.shutdown()


if __name__ == '__main__':
	main()

