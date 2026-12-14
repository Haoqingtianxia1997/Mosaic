## Prerequisites
All commands followed need to be used under the path :.../manipulation_ws .
```bash
sudo iptables -I INPUT 1 -s 192.168.2.55 -j ACCEPT
ros2 launch franka_bringup gravity_compensation_example_controller.launch.py robot_ip:=192.168.2.55 use_rviz:=True
# ros2 launch franka_moveit_config moveit_new.launch.py
ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=192.168.2.55


#If sometimes something wrong, do:
source install/setup.bash
```


# vision
```bash
# right camera
ros2 launch zed_wrapper zed_camera.launch.py camera_name:=zedr camera_model:=zed2 serial_number:=21177909 publish_urdf:=true publish_tf:=false publish_map_tf:=false publish_imu_tf:=false 

ros2 launch zed_wrapper zed_camera.launch.py \
  camera_name:=zedr \
  camera_model:=zed2 \
  serial_number:=21177909 \
  publish_urdf:=true \
  publish_tf:=false \
  publish_map_tf:=false \
  publish_imu_tf:=false \
  ros_params_override_path:=/home/mosaic/zed_cfg/zed_no_tracking.yaml

# left camera
ros2 launch zed_wrapper zed_camera.launch.py camera_name:=zedl camera_model:=zed2 serial_number:=29934236 publish_urdf:=true publish_tf:=false publish_map_tf:=false publish_imu_tf:=false 

ros2 launch zed_wrapper zed_camera.launch.py \
  camera_name:=zedl \
  camera_model:=zed2 \
  serial_number:=29934236 \
  publish_urdf:=true \
  publish_tf:=false \
  publish_map_tf:=false \
  publish_imu_tf:=false \
  ros_params_override_path:=/home/mosaic/zed_cfg/zed_no_tracking.yaml

# gesture camera
# ros2 launch realsense2_camera rs_launch.py enable_rgbd:=true enable_sync:=true align_depth.enable:=true depth_module.depth_profile:=848x480x30 rgb_camera.color_profile:=848x480x30
ros2 launch realsense2_camera rs_launch.py \
  pointcloud.enable:=true \
  align_depth.enable:=true \
  decimation_filter.enable:=true \
  spatial_filter.enable:=true \
  temporal_filter.enable:=true \
  hole_filling_filter.enable:=true

# image service node for left camera
ros2 run action image_saver

# calibration
ros2 launch aruco_pose_estimation aruco_pose_estimation.launch.py

python3 /home/mosaic/mosaic/manipulation_ws/camera_calibration/calibration_toolbox/calibration_toolbox/calibrator_node.py --data_path /home/mosaic/mosaic/manipulation_ws/camera_calibration/calibration_toolbox/calibration_data

python3 /home/mosaic/mosaic/manipulation_ws/camera_calibration/calibration_toolbox/calibration_toolbox/calibration.py --data_path /home/mosaic/mosaic/manipulation_ws/camera_calibration/calibration_toolbox/calibration_data --calib_type EBCB
```


## launch:
```bash
cd manipulation_ws
ros2 launch action mosaic_launch.py
```

## high level main:
```bash
cd high_level
# 根据 --participant 自动将夹爪及物体 mesh 保存到
# saved_intention_data/<participant>_folder/grasp/ 或 unknown_folder/grasp/
python3 1.main.py --participant P001
```

## high level grasp precompute
```bash
python3 src/grasp/grasp_cache.py
```

## visualize grasp results:
```bash
# 逐个浏览某 participant 的所有 grasp 结果（关闭窗口跳下一个）
python3 saved_intention_data/visualize_grasp.py --participant P001

# 只查看第 N 个
python3 saved_intention_data/visualize_grasp.py --participant P001 --idx 2
```

## intention
```bash

#intention_detection:
python3 src/action/action/intention_detection.py

#Debug intention_detection:
ros2 topic pub /label_output action_interfaces/msg/Labels "{gaze_info: '[]', gesture_info: '[{\"label\": \"ketchup bottle\", \"score\": 0.3533}]'}"

# read_file ros node for speech.txt
ros2 run action read_file

#Debug read_file:
ros2 topic pub /file_status action_interfaces/msg/FileStatus "{changed: true, content: 'hello world'}"

#intention_llm:
python3 src/action/action/intention_llm.py --participant_code P001  # P001 is a participant code example.

# --combined_score: 调用 LLM 前把 gesture 和 gaze 的 score 按 label 相乘（缺失的 label 记为 0.0001），
# 再除以总和归一化，只把这组融合 score 发给 LLM（使用 intention_system_prompt_combined）。
# 保存的 JSON 里会额外多一个 intention_llm_input.combined_label_score 字段；不加该参数时行为与原来一致。
python3 src/action/action/intention_llm.py --participant_code P001 --combined_score

# bag_record: 录制 ROS bag 并保存点云数据
# 根据 --participant 自动选择存储路径：
#   - 若 saved_intention_data/<participant>_folder/ 存在 → 存入该文件夹下的 NN/bag/
#   - 否则 → 存入 saved_intention_data/unknown_folder/NN/bag/
python3 src/action/action/bag_record.py --participant P001

# 单开一个 terminal 统一切换 test 模式（作用于 1.main.py / bag_record.py / intention_llm.py）：
#   test      → 之后保存的数据名带 test_ 前缀
#   test_over → 恢复正常命名
python3 src/action/action/test_mode_control.py



```
## move
```bash
ros2 topic pub --once /fr3_arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "
joint_names: ['fr3_joint1', 'fr3_joint2', 'fr3_joint3', 'fr3_joint4', 'fr3_joint5', 'fr3_joint6', 'fr3_joint7']
points:
- positions: [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0]
  time_from_start: {sec: 3, nanosec: 0}
"

ros2 run action move_service_default 0.4 0.3 0.15 1.0 0.0 0.0 0.0

ros2 run action move_service_default 0.6 0.0 0.5 1.0 0.0 0.0 0.0
```


# gripper example
```bash
ros2 action send_goal /fr3_gripper/move franka_msgs/action/Move "{width: 0.08, speed: 0.1}"
```

```bash
ros2 action send_goal /fr3_gripper/move franka_msgs/action/Move "{width: 0.01, speed: 0.1}" 
```

```bash
ros2 action send_goal /fr3_gripper/grasp franka_msgs/action/Grasp "{width: 0.01, speed: 0.1, force: 20.0, epsilon: {inner: 0.01, outer: 0.01}}"
```






## element action
forward_kinematic:
```bash
ros2 run action forward_kinematic
ros2 service call /fk_service action_interfaces/srv/Fk "{}"

```

move_service:
```bash
ros2 run action move
ros2 service call /move_service action_interfaces/srv/Move "{x: 0.5, y: 0.0, z: 0.5, qx: 1.0, qy: 0.0, qz: 0.0, qw: 0.0}"
```

move_cartesian:
```bash
ros2 run action move_cartesian
ros2 service call /move_cartesian_service action_interfaces/srv/Move "{x: 0.4, y: 0.3, z: 0.3, qx: 1.0, qy: 0.0, qz: 0.0, qw: 0.0}"
```

close:
```bash
ros2 run action close
ros2 service call /close_service std_srvs/srv/Trigger "{}"
```

open:
```bash
ros2 run action open
ros2 service call /open_service std_srvs/srv/Trigger "{}"
```

reset:
```bash
ros2 run action reset
ros2 service call /reset_service std_srvs/srv/Trigger
```

stir:
```bash
ros2 run action stir
ros2 service call /stir_service action_interfaces/srv/Stir "{center_x: 0.62, center_y: -0.37, center_z: 0.49, radius: 0.05, start_angle_deg: 0.0, move_down_offset: 0.1, speed: 0.5, stir_time: 30}"
```


add:
```bash
ros2 run action add
ros2 service call /add_service action_interfaces/srv/Add "{times: 2}"
```

grasp:
```bash
ros2 run action grasp

# salt
ros2 service call /grasp_service action_interfaces/srv/Grasp "{x_prep: 0.434, y_prep: 0.561, z_prep: 0.523, qx_prep: 0.725, qy_prep: 0.688, qz_prep: 0.023, qw_prep: -0.007, x_grasp: 0.434, y_grasp: 0.561, z_grasp: 0.223, qx_grasp: 0.725, qy_grasp: 0.688, qz_grasp: 0.023, qw_grasp: -0.007}"

# pepper
ros2 service call /grasp_service action_interfaces/srv/Grasp "{x_prep: 0.27, y_prep: 0.561, z_prep: 0.523, qx_prep: 0.725, qy_prep: 0.688, qz_prep: 0.023, qw_prep: -0.007, x_grasp: 0.27, y_grasp: 0.561, z_grasp: 0.223, qx_grasp: 0.725, qy_grasp: 0.688, qz_grasp: 0.023, qw_grasp: -0.007}"
```

grasp detection:
```bash
ros2 run action grasp_detection

ros2 service call /grasp_detection_service action_interfaces/srv/GraspDetect
```
return_back:
```bash
ros2 run action return_back

# salt
ros2 service call /return_back_service action_interfaces/srv/ReturnBack "{x_prep: 0.434, y_prep: 0.561, z_prep: 0.523, qx_prep: 0.725, qy_prep: 0.688, qz_prep: 0.023, qw_prep: -0.007, x_place: 0.434, y_place: 0.561, z_place: 0.223, qx_place: 0.725, qy_place: 0.688, qz_place: 0.023, qw_place: -0.007}"

# pepper
ros2 service call /return_back_service action_interfaces/srv/ReturnBack "{x_prep: 0.27, y_prep: 0.561, z_prep: 0.523, qx_prep: 0.725, qy_prep: 0.688, qz_prep: 0.023, qw_prep: -0.007, x_place: 0.27, y_place: 0.561, z_place: 0.223, qx_place: 0.725, qy_place: 0.688, qz_place: 0.023, qw_place: -0.007}"
```

## TF tree
```bash
# zedr
ros2 run tf2_ros static_transform_publisher \
  --x 0.7727273219 --y 0.5065691716 --z 0.3050014600 \
  --qx -0.2449390124 --qy -0.2284580696 --qz 0.8446543974 --qw -0.4175772259 \
  --frame-id base --child-frame-id zedr_camera_link

# zedl
ros2 run tf2_ros static_transform_publisher \
  --x 0.1409330674 --y -0.5447520778 --z 0.4886525518 \
  --qx -0.1114101577 --qy 0.3158089588 --qz 0.3621094777 --qw 0.8699018361 \
  --frame-id base_link --child-frame-id zedl_camera_link

# realsense
ros2 run tf2_ros static_transform_publisher \
  --x 0.9145475132 --y 0.3484250069 --z 0.9797383601 \
  --qx -0.4989051376 --qy -0.3421742952 --qz 0.7385606475 --qw -0.2975543402 \
  --frame-id base --child-frame-id camera_link

# same base
ros2 run tf2_ros static_transform_publisher \
--x 0 --y 0 --z 0 \
--qx 0 --qy 0 --qz 0 --qw 1 \
--frame-id base --child-frame-id base_link

# adjust extrinsic
ros2 run tf2_ros tf2_echo base zedl_left_camera_optical_frame

ros2 run tf2_ros tf2_echo base zedr_left_camera_optical_frame
```

## offline intention llm ablation test:

```bash
# Use the latest JSON for a participant, with both gesture and gaze enabled
python src/action/action/offline_intention_llm.py --participant_code P001

# Use a specified JSON, disable gesture
python src/action/action/offline_intention_llm.py P002_intention_data_20260610_171832_917448.json --participant_code P001 --no-gesture

# Use a specified JSON, disable gaze
python src/action/action/offline_intention_llm.py P001_intention_data_20260320_101010_123456.json --participant_code P001 --no-gaze

# Disable both
python src/action/action/offline_intention_llm.py P001_intention_data_20260320_101010_123456.json --participant_code P001 --no-gesture --no-gaze

# Combined score: fuse gesture x gaze scores (same as intention_llm.py --combined_score).
# The combined score is recomputed from gesture_label / gaze_label in the JSON, so it also works on
# old JSONs without combined_label_score, and can be combined with --no-gesture / --no-gaze.
python src/action/action/offline_intention_llm.py --participant_code P001 --combined_score
python src/action/action/offline_intention_llm.py P001_intention_data_20260320_101010_123456.json --participant_code P001 --combined_score
python src/action/action/offline_intention_llm.py P001_intention_data_20260320_101010_123456.json --participant_code P001 --combined_score --no-gaze

# If your data folder is saved_intention_input/P001_folder or saved_intention_input/P001,
# set participant_code to P001.
```


# Save Images from 3 cameras
```bash
python3 collect_image_from_cameras.py
```

# Camera calibration
Specify camera topic name, what kind of marker to use, aruco/apriltag marker size or charuco board config, and marker/board pose w.r.t robot base. Output is the extrinsics from robot base to camera optical link. Details in cam_calib.py header.
```bash
python3 cam_calib.py \
  --topic /zedl/zed_node/rgb/image_rect_color \
  --marker-type charuco --charuco-dict DICT_5X5_100 \
  --charuco-squares 5 7 --charuco-square-length 0.035 --charuco-marker-length 0.025 \
  --board-pose 0.43 0.33 0.0 180 0 0 --output zedl_extrinsic.yaml --show
```