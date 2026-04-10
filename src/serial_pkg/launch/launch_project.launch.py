from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        # Node(
        #     package="serial_pkg",
        #     executable = "serial_raw_node",
        #     name= "rpm_pub_node",
        #     parameters=[
        #         {"port,": "/dev/ttyACM0"},
        #         {"baudrate" : 115200}
        #     ]
        # ),
        Node(
           package="serial_pkg",
            executable = "serial_Rlc_node",
            name= "serial_Rlc_node",
            parameters=[
                {"port,": "/dev/ttyUSB0"},
                {"baudrate" : 115200}
            ]
        ),
       Node(
           package="serial_pkg",
            executable = "serial_driver_node",
            name= "serial_driver_node",
            parameters=[
                {"port,": "/dev/ttyUSB0"},
                {"baudrate" : 115200}
            ]
        ),
        ExecuteProcess(
            cmd= ['ros2','topic','echo','/speed'],
            output = 'screen'
        )
    ])
