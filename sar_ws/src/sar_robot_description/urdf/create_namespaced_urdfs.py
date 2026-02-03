#!/usr/bin/env python3
import re

# Read the base URDF
with open('/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_robot_description/urdf/turtlebot3_waffle.urdf', 'r') as f:
    content = f.read()

# Create robot1 version
robot1_content = content
robot1_content = re.sub(r'name="(base_|wheel_|caster_|scan_|camera_|imu_)', r'name="robot1_\1', robot1_content)
robot1_content = re.sub(r'link="(base_|wheel_|caster_|camera_|imu_)', r'link="robot1_\1', robot1_content)
robot1_content = re.sub(r'frame>(odom|base_footprint|base_scan|camera_optical_link)', r'frame>robot1_\1', robot1_content)

with open('/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_robot_description/urdf/turtlebot3_waffle_robot1.urdf', 'w') as f:
    f.write(robot1_content)

# Create robot2 version
robot2_content = content
robot2_content = re.sub(r'name="(base_|wheel_|caster_|scan_|camera_|imu_)', r'name="robot2_\1', robot2_content)
robot2_content = re.sub(r'link="(base_|wheel_|caster_|camera_|imu_)', r'link="robot2_\1', robot2_content)
robot2_content = re.sub(r'frame>(odom|base_footprint|base_scan|camera_optical_link)', r'frame>robot2_\1', robot2_content)

with open('/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_robot_description/urdf/turtlebot3_waffle_robot2.urdf', 'w') as f:
    f.write(robot2_content)

print('Created robot1 and robot2 URDFs successfully')
