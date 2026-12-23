# Launch file for m2
import yaml
import os
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.actions import  Node
from launch_ros.actions.node import ExecuteProcess
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
import shutil


#### PATH TO MODAQ CONFIG FILE ######
## FYI THIS PULLS THE FILE FROM THE INSTALL DIRECTORY, NOT THE SRC DIRECTORY
configName = 'm2_config.yaml'
config = os.path.join(
      get_package_share_directory('m2_launch'),
      'config',
      configName
      )

cfg = yaml.safe_load(open(config))
logPath = cfg["M2Supervisor"]["ros__parameters"]["loggerPath"]

systemStartTime = datetime.utcnow().strftime("%Y_%m_%d_%H_%M_%S")
## Copy config file for later review
shutil.copy(config, logPath+"/"+systemStartTime+"_"+configName)

dataPath = f"{cfg['BagRecorder']['ros__parameters']['dataFolder']}/Bag_{systemStartTime}"


## Secrets
emlConfig = yaml.safe_load(open("/home/m2/.modaq/email_config.yaml"))
emailSendAddr = emlConfig["emailSendAddr"]
emailSendPwd = emlConfig["emailSendPwd"]

def generate_launch_description():
  supervisor = Node(
    package    = "m2_supervisor",
    executable = "m2_supervisor_node",
    name = "M2Supervisor",
    parameters = [config, {"emailSendAddr": emailSendAddr, "emailSendPwd": emailSendPwd}], #override with email secrets
    output="screen",
    respawn = True
  )

  remaining_nodes = [
    Node(
      name = "AdnavCompass",
      package = 'adnav_driver',
      executable = 'adnav_driver',
      emulate_tty = True,
      output = 'screen',
      arguments=['--ros-args', '--log-level', 'error'],
      parameters = [config],
      respawn = True

    ),
    Node(
      package='workhorse_adcp',
      executable='adcp_node_serial_async',
      name='Workhorse',
      output='screen',
      parameters=[config],
      respawn = True
        ),
    Node(
      package    = "bag_recorder",
      executable = "bag_recorder_node",
      ## Automatically gets named BagRecorded - do not add name= ""
      parameters = [config],
      output="screen",
      respawn = True
    ),
    Node(
      package='nmea_comms',
      executable='serial_node',
      name='WX',
      parameters=[config],
      output='screen',
      #arguments=['--ros-args', '--log-level', 'debug'], ,
      respawn = True   
    ),
    Node(
      package='nmea_comms',
      executable='serial_node',
      name='SVS',
      parameters=[config],
      output='screen',
      #arguments=['--ros-args', '--log-level', 'debug'],  ,
      respawn = True  
    ),
    Node(
      package='renogy_rover',
      executable='rover_status_publisher',
      name='Renogy',
      parameters=[config],
      output='screen',
      respawn = True
    ),
    Node(
      package='renogy_rover',
      executable='power_control_node',
      name='PowerControl',
      parameters=[config],
      output='screen',
      respawn = True
    ),
    Node(
      package='time_sync_status',
      executable='time_sync_status_node',
      name='TimeSync',
      parameters=[config],
      output='screen',
      respawn = True
    ),
    Node(
    package    = "aws_s3_uploader",
    executable = "aws_s3_uploader",
    name = "AWSUploader",
    output="screen",
    respawn = True,
    parameters = [config]
    ),
  ]

  return LaunchDescription([
    RegisterEventHandler(
      OnProcessStart(
        target_action=supervisor,
        on_start=remaining_nodes,
      )
    ),
    supervisor,
  ])

