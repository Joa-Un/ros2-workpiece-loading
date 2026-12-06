from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    task_node = Node(
        package="workpiece_task",
        executable="workpiece_task_node",
        name="workpiece_task",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"frame_id": "base"},
            {"tip_link": "fr3_hand_tcp"},
            {"rod_slot_index": 0},
            {"tray_x": 0.45, "tray_y": -0.18, "tray_z": 0.90},
            {"workpiece_x": 0.68, "workpiece_y": 0.18, "workpiece_z": 0.90},
            {"pick_height": 1.04, "pre_pick_height": 1.15},
            {"lift_height": 1.25},
            {"pre_place_height": 1.18},
            # Calibrate these two heights for the actual TCP/rod geometry.
            {"pre_insert_height": 1.15, "insert_height":1.04},
            {"insertion_speed": 0.025},
            {"max_insertion_force": 20.0},
            {"wrench_topic": "/sensor_joint/force_torque/fake"},
        ],
    )
    return LaunchDescription([task_node])
