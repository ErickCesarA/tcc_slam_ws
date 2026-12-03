from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    local=Path(__file__).resolve().parent
    b=Path(get_package_share_directory('tcc_slam_bringup'))
    e=Path(get_package_share_directory('mrpt_ekf_slam_2d'))
    return LaunchDescription([
        ExecuteProcess(cmd=[sys.executable,str(local/'filtrar_tf.py')],output='screen'),
        ExecuteProcess(cmd=[sys.executable,str(b/'scripts/landmark_detector.py'),'--ros-args','-p','use_sim_time:=true'],output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(e/'launch/ekf_slam_2d.launch.py')),launch_arguments={'use_sim_time':'true','ini_filename':str(b/'config/mrpt/ekf_slam.ini'),'global_frame_id':'map','odom_frame_id':'odom','base_frame_id':'base_link','sensor_source':'/landmark_observations','launch_rviz':'false'}.items()),
        ExecuteProcess(cmd=[sys.executable,str(b/'scripts/ekf_map_builder.py'),'--ros-args','-p','use_sim_time:=true'],output='screen'),
    ])
