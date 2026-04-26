from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
	pkg_path = FindPackageShare("my_robot_description").find("my_robot_description")
	urdf_file = os.path.join(pkg_path, "urdf", "brazo_5dof.urdf")

	robot_description = ParameterValue(
    	Command(['cat ', urdf_file]),
    	value_type=str
	)

	return LaunchDescription([
    	Node(
        	package='robot_state_publisher',
        	executable='robot_state_publisher',
        	parameters=[{'robot_description': robot_description}],
        	output='screen'
    	),
    
    
    	Node(
        	package='rviz2',
        	executable='rviz2',
        	output='screen'
    	)
	])

