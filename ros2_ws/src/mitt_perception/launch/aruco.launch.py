# Copyright 2026 Jaerock Kwon
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
ArUco detector, optionally with the RealSense driver and RViz.

  ros2 launch mitt_perception aruco.launch.py                # all three
  ros2 launch mitt_perception aruco.launch.py camera:=false  # driver already up
  ros2 launch mitt_perception aruco.launch.py rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("mitt_perception")
    camera = LaunchConfiguration("camera")
    rviz = LaunchConfiguration("rviz")

    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true",
                              description="Start the RealSense driver"),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="Open RViz with raw + detection images"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("realsense2_camera"),
                "launch", "rs_launch.py")),
            condition=IfCondition(camera),
        ),
        Node(
            package="mitt_perception",
            executable="aruco_detector.py",
            name="aruco_detector",
            parameters=[os.path.join(share, "config", "aruco.yaml")],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", os.path.join(share, "rviz", "aruco.rviz")],
            condition=IfCondition(rviz),
        ),
    ])
