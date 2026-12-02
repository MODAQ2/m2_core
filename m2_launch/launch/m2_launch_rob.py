# Launch file for m2
import yaml
import os
from launch import LaunchDescription
from launch_ros.actions import  Node
from launch_ros.actions.node import ExecuteProcess
from datetime import datetime
from ament_index_python.packages import get_package_share_directory

# ros2 launch m2_launch m2_launch.py

#### PATH TO MODAQ CONFIG FILE ######
## FYI THIS PULLS THE FILE FROM THE INSTALL DIRECTORY, NOT THE SRC DIRECTORY
config = os.path.join(
      get_package_share_directory('m2_launch'),
      'config',
      'm2_config.yaml'
      )


cfg = yaml.safe_load(open(config))

systemStartTime = datetime.utcnow().strftime("%Y_%m_%d_%H_%M_%S")
dataPath = f"{cfg['BagRecorder']['ros__parameters']['dataFolder']}/Bag_{systemStartTime}"

def generate_launch_description():

  return LaunchDescription([
    Node(
      package='labjack_t8_ros2',
      executable='labjack_ain_streamer',
      name='T8AINStreamer',
      output='screen',
      #parameters=[config],
      arguments=[]
     ),
    Node(
      package='rosbridge_server_m2',
      executable='rosbridge_websocket',
      name='rosbridge',
      parameters=[{'delay_between_messages': 0}],
      #              'max_message_size': 100}]
    ),
    Node(
      package='labjack_t8_ros2',
      executable='labjack_dio_reader',
      name='dio_reader'
    ),
    Node(
      package='labjack_t8_ros2',
      executable='labjack_hmi_control',
      name='do_control'
        ),
    Node(
          package='labjack_t8_ros2',
          executable='labjack_do_node',
          name='do_writer'
            ),
    Node(
      # this is a service that can be used to query the ROS graph from a rosbridge client
      package="rosapi",
      executable="rosapi_node",
      name="rosapi",
      parameters=[{'topics_pub_glob': "[*]",
                   'topics_sub_glob': "[*]",
                   'params_glob': "[*]",
                   'services_glob': "[*]",}],
    )
  #ExecuteProcess(
  #  cmd=[["ros2 bag record topics ",
  #         " ".join([str(v) for v in cfg['BagRecorder']['ros__parameters']['loggedTopics']]),
  #          f" -d {cfg['BagRecorder']['ros__parameters']['fileDuration']} ",
  #          f"-o {dataPath}",
  #           " -s mcap"]],
  #  shell=True)

  ]                     
  )

