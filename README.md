
# ROS2 Building BabyBot
### BabyBot URDF and Simulations
#### 1. BabyBot URDF Definition and Robot Model Simulation in RViz
- Create "babybot_description" package
```
cd ~/dev_ws/src
ros2 pkg create babybot_description
```
- Create a "urdf" folder in the babybot_description package
- Create a new file "babybot.urdf.xacro" and add below content. The robot name is babybot.
- Define the link of robot
```
<?xml version="1.0"?>
<robot name="babybot" xmlns:xacro="http://www.ros.org/wiki/xacro">

    <link name="base_footprint"/>

    <link name="base_link">
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0"/>
            <geometry>
                <mesh filename="package://babybot_description/meshes/base_link.STL"/>
            </geometry>
        </visual>
    </link>

    <link name="wheel_right_link">
        <visual>
            <origin rpy="1.57 0 0" xyz="0 0 0"/>
            <geometry>
                <mesh filename="package://babybot_description/meshes/wheel_right_link.STL"/>
            </geometry>
        </visual>
    </link>

    <link name="wheel_left_link">
        <visual>
            <origin rpy="-1.57 0 0" xyz="0 0 0"/>
            <geometry>
                <mesh filename="package://babybot_description/meshes/wheel_left_link.STL"/>
            </geometry>
        </visual>
    </link>

    <link name="caster_front_link">
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0" />
            <geometry>
                <mesh filename="package://babybot_description/meshes/caster_front_link.STL"/>
            </geometry>
        </visual>
    </link>

    <link name="caster_rear_link">
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0" />
            <geometry>
                <mesh filename="package://babybot_description/meshes/caster_rear_link.STL"/>
            </geometry>
        </visual>
    </link>

</robot>
```
- Define the joints between links
```
    <joint name="base_joint" type="fixed">
        <parent link="base_footprint"/>
        <child link="base_link"/>
        <origin rpy="0 0 0" xyz="0 0 0.033"/>
    </joint>

    <joint name="wheel_right_joint" type="continuous">
        <parent link="base_link"/>
        <child link="wheel_right_link"/>
        <axis xyz="0 1 0"/>
        <origin rpy="0 0 0" xyz="0 -0.07 0"/>
    </joint>

    <joint name="wheel_left_joint" type="continuous">
        <parent link="base_link"/>
        <child link="wheel_left_link"/>
        <axis xyz="0 1 0"/>
        <origin rpy="0 0 0" xyz="0 0.07 0"/>
    </joint>

    <joint name="caster_front_joint" type="fixed">
        <parent link="base_link"/>
        <child link="caster_front_link"/>
        <origin rpy="0 0 0" xyz="0.04755 0 -0.0275"/>
    </joint>

    <joint name="caster_rear_joint" type="fixed">
        <parent link="base_link"/>
        <child link="caster_rear_link"/>
        <origin rpy="0 0 0" xyz="-0.04755 0 -0.0275"/>
    </joint>
```
- Update CMakeLists.txt to install "urdf" and "meshes" folders. Add below lines to CMakeLists.txt
```
install(
   DIRECTORY urdf meshes
   DESTINATION share/${PROJECT_NAME}/
)
```
- Colcon build the package and source the setup.bash
- Launch it in ROS RViz using robot_state_publisher and joint_state_publisher_gui
- Terminal 1:
```
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro `ros2 pkg prefix --share babybot_description`/urdf/babybot.urdf.xacro)"
```
- Terminal 2:
```
ros2 run joint_state_publisher_gui joint_state_publisher_gui
```
- Terminal 3:
```
ros2 run rviz2 rviz2
```
- Add "RobotModel" and "TF" to RViz. You need to set RobotModel "Fixed Frame" to "base_footprint", "Description Topic" to "/robot_description",
  - Fixed Frame: base_footprint
  - Description Topic: /robot_description

#### 2. RViz Configuration Setup and Saving
- With above RViz (Terminal 3) running
- Create "rviz" folder in the babybot_description package
- Save the RViz view/config to rviz folder, file name "display.rviz".

#### 3. Launch file for BabyBot in RViz
- Create a "launch" folder, then add "display.launch.py" file to the folder.
- Add the "display.launch.py" content as below, save the file.
```
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration

def generate_launch_description():

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(get_package_share_directory("babybot_description"),"urdf","babybot.urdf.xacro"),
    )

    robot_description = ParameterValue(Command(["xacro ",LaunchConfiguration("model")]),value_type=str)
    
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]
    )

    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui"
    )

    rviz_node =Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d",os.path.join(get_package_share_directory("babybot_description"),"rviz","display.rviz")]
    )

    return LaunchDescription([
        model_arg,
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz_node
    ])
```
- Update "rviz" and "launch" in CMakeLists.txt
```
install (
  DIRECTORY urdf meshes rviz launch
  DESTINATION share/${PROJECT_NAME}/
)
```
- Colcon build and launch
```
ros2 launch babybot_description display.launch.py
```

> [!IMPORTANT]
> - It is good to run multiple nodes (robot_state_publisher, joint_state_publisher and rviz2) using a launch file.
> - Instead of running multiple nodes in many terminals, use a launch file.


#### 4. Babybot Differential Drive and Simulation in Gazebo
- Add "collision" and "inertial" tags to each "link". These help to simulate the moment of inertia when each link collides at the collision boundary in the real-world.
- Replace below in the "babybot.urdf.xacro" file.
```
<?xml version="1.0"?>
<robot name="babybot" xmlns:xacro="http://www.ros.org/wiki/xacro">

    <link name="base_footprint"/>

    <link name="base_link">
        <inertial>
            <origin xyz="0 0 0.04" rpy="0.0 0.25 0.3" />
            <mass value="8.2573504e-01"/>
            <inertia ixx="2.2124416e-02" ixy="-1.2294101e-04" ixz="3.4938785e-04"
                     iyy="2.1193702e-02" iyz="-5.0120904e-05"
                     izz="2.0064271e-02" />
        </inertial>
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0"/>
            <geometry>
                <mesh filename="package://babybot_description/meshes/base_link.STL"/>
            </geometry>
        </visual>
        <collision>
            <origin rpy="0 0 0" xyz="0 0 0"/>
            <geometry>
                <mesh filename="package://babybot_description/meshes/base_link.STL"/>
            </geometry>
        </collision>
    </link>

    <link name="wheel_right_link">
        <inertial>
            <origin xyz="0 -0.014 0" rpy="0 0 0" />
            <mass value="0.0530086090966721" />
            <inertia ixx="1.88176298336665E-05" ixy="-4.8444933029987E-10" ixz="1.88163708851143E-08"
                     iyy="3.11510738647764E-05" iyz="-6.93560663069607E-11"
                     izz="1.8801969558182E-05" />
        </inertial>
        <visual>
            <origin rpy="1.57 0 0" xyz="0 0 0"/>
            <geometry>
                <mesh filename="package://babybot_description/meshes/wheel_right_link.STL"/>
            </geometry>
        </visual>
        <collision>
            <origin xyz="0 -0.015 0" rpy="1.57 0 0"/>
            <geometry>
                <sphere radius="0.033"/>
            </geometry>
        </collision>
    </link>

    <link name="wheel_left_link">
        <inertial>
            <origin xyz="0 0.014 0" rpy="0 0 0" />
            <mass value="0.0530086043217644" />
            <inertia ixx="1.8792911368909E-05"  ixy="3.31256392204584E-10" ixz="-1.14082001662767E-08"
                     iyy="3.11510738759073E-05" iyz="-3.60499245082192E-10"
                     izz="1.88266886146847E-05" />
        </inertial>
        <visual>
            <origin rpy="-1.57 0 0" xyz="0 0 0"/>
            <geometry>
                <mesh filename="package://babybot_description/meshes/wheel_left_link.STL"/>
            </geometry>
        </visual>
        <collision>
            <origin xyz="0 0.015 0" rpy="1.57 0 0"/>
            <geometry>
                <sphere radius="0.033"/>
            </geometry>
        </collision>
    </link>

    <link name="caster_front_link">
        <inertial>
            <origin xyz="3.89968128948481E-07 2.40073004698083E-07 0.00219173397061506" rpy="0 0 0" />
            <mass value="1.44379265037903E-06" />
            <inertia ixx="7.23075276010246E-11" ixy="-6.10956883467859E-16" ixz="2.22849693525031E-15"
                     iyy="3.8713793085917E-11"  iyz="2.93909858781952E-15"
                     izz="1.00967486676306E-10" />
        </inertial>
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0" />
            <geometry>
                <mesh filename="package://babybot_description/meshes/caster_front_link.STL"/>
            </geometry>
        </visual>
        <collision>
            <origin xyz="0 0 0" rpy="0 0 0"/>
            <geometry>
                <sphere radius="0.005"/>
            </geometry>
        </collision>
    </link>

    <link name="caster_rear_link">
        <inertial>
            <origin xyz="3.8996812895542E-07 2.40073004698083E-07 0.00219173397061509" rpy="0 0 0" />
            <mass value="1.44379265037902E-06" />
            <inertia ixx="7.23075276010246E-11" ixy="-6.10956872363424E-16" ixz="2.22849693527207E-15"
                     iyy="3.87137930859167E-11" iyz="2.939098587861E-15"
                     izz="1.00967486676306E-10" />
        </inertial>
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0" />
            <geometry>
                <mesh filename="package://babybot_description/meshes/caster_rear_link.STL"/>
            </geometry>
        </visual>
        <collision>
            <origin xyz="0 0 0" rpy="0 0 0"/>
            <geometry>
                <sphere radius="0.005"/>
            </geometry>
        </collision>
    </link>

    <joint name="base_joint" type="fixed">
        <parent link="base_footprint"/>
        <child link="base_link"/>
        <origin rpy="0 0 0" xyz="0 0 0.033"/>
    </joint>

    <joint name="wheel_right_joint" type="continuous">
        <parent link="base_link"/>
        <child link="wheel_right_link"/>
        <axis xyz="0 1 0"/>
        <origin rpy="0 0 0" xyz="0 -0.07 0"/>
    </joint>

    <joint name="wheel_left_joint" type="continuous">
        <parent link="base_link"/>
        <child link="wheel_left_link"/>
        <axis xyz="0 1 0"/>
        <origin rpy="0 0 0" xyz="0 0.07 0"/>
    </joint>

    <joint name="caster_front_joint" type="fixed">
        <parent link="base_link"/>
        <child link="caster_front_link"/>
        <origin rpy="0 0 0" xyz="0.04755 0 -0.0275"/>
    </joint>

    <joint name="caster_rear_joint" type="fixed">
        <parent link="base_link"/>
        <child link="caster_rear_link"/>
        <origin rpy="0 0 0" xyz="-0.04755 0 -0.0275"/>
    </joint>

</robot>
```
- Create "babybot_gazebo.xacro" file in "urdf" folder, add below for Gazebo differential drive simulation. This will simulate two-wheel differential drive.
```
<?xml version="1.0"?>
<robot name="babybot" xmlns:xacro="http://www.ros.org/wiki/xacro">

    <gazebo reference="base_link">
        <material>Gazebo/Black</material>
    </gazebo>

    <gazebo reference="wheel_right_link">
        <material>Gazebo/Blue</material>
        <mu1>100000000000000.0</mu1>
        <mu2>100000000000000.0</mu2>
        <kp>1000000000000.0</kp>
        <kd>10.0</kd>
        <minDepth>0.001</minDepth>
        <maxVel>0.1</maxVel>
        <fdir1>1 0 0</fdir1>
    </gazebo>

    <gazebo reference="wheel_left_link">
        <material>Gazebo/Blue</material>
        <mu1>100000000000000.0</mu1>
        <mu2>100000000000000.0</mu2>
        <kp>1000000000000.0</kp>
        <kd>10.0</kd>
        <minDepth>0.001</minDepth>
        <maxVel>0.1</maxVel>
        <fdir1>1 0 0</fdir1>
    </gazebo>

    <gazebo reference="caster_front_link">
        <material>Gazebo/Blue</material>
        <mu1>0.1</mu1>
        <mu2>0.1</mu2>
        <kp>1000000.0</kp>
        <kd>100.0</kd>
        <minDepth>0.001</minDepth>
        <maxVel>0.1</maxVel>
    </gazebo>

    <gazebo reference="caster_rear_link">
        <material>Gazebo/Blue</material>
        <mu1>0.1</mu1>
        <mu2>0.1</mu2>
        <kp>1000000.0</kp>
        <kd>100.0</kd>
        <minDepth>0.001</minDepth>
        <maxVel>0.1</maxVel>
    </gazebo>

    <gazebo>
        <plugin name="diff_drive_control" filename="libgazebo_ros_diff_drive.so">

            <!-- Update rate in Hz -->
            <update_rate>50</update_rate>

            <!-- wheels -->
            <left_joint>wheel_left_joint</left_joint>
            <right_joint>wheel_right_joint</right_joint>

            <!-- kinematics -->
            <wheel_separation>0.45</wheel_separation>
            <wheel_diameter>0.2</wheel_diameter>

            <!-- output -->
            <publish_odom>true</publish_odom>
            <publish_odom_tf>true</publish_odom_tf>
            <publish_wheel_tf>true</publish_wheel_tf>

            <odometry_topic>odom</odometry_topic>
            <odometry_frame>odom</odometry_frame>
            <robot_base_frame>base_footprint</robot_base_frame>

        </plugin>
    </gazebo>

</robot>
```
- Before complete, we need to include "babybot_gazebo.xacro" in the "babybot.urdf.xacro" file.
```
    <!-- is_sim : True/False use Gazebo controller or babybot_firmware -->
    <xacro:arg name="is_sim" default="true"/>

    <!-- Gazebo Simulation-->
    <xacro:if value="$(arg is_sim)">   
        <xacro:include filename="$(find babybot_description)/urdf/babybot_gazebo.xacro"/>
    </xacro:if>
```
- Colcon build the package and source the setup.bash
- Launch Gazebo simulation and spawn the BabyBot.
- Terminal 1:
```
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro `ros2 pkg prefix --share babybot_description`/urdf/babybot.urdf.xacro)"
```
- Terminal 2:
```
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:$HOME/dev_ws/install/babybot_description/share
ros2 launch gazebo_ros gazebo.launch.py
```
- Terminal 3:
```
ros2 run gazebo_ros spawn_entity.py -topic robot_description -entity babybot_robot
```
- Terminal 4:
> [!TIP]
> Control your robot using topic /cmd_vel.
> 
```
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "linear:
  x: 0.2
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.2"
```

### 5. BabyBot Lidar and Imu Simulation in Gazebo
- Add laser and imu links and joints to the bottom of "babybot.urdf.xacro" file.
```
    <link name="imu_link">
        <inertial>
          <origin xyz="-0.00552433659106688 0.000168210391520346 0.000514000497342681" rpy="0 0 0" />
          <mass value="0.000528415362211671" />
          <inertia ixx="1.46176048428261E-08" ixy="1.40015117949421E-10" ixz="-1.99633872937403E-12"
                   iyy="8.59662482954888E-09" iyz="7.52375112767959E-12"
                   izz="2.30279421279312E-08" />
        </inertial>
        <visual>
            <origin xyz="0 0 0" rpy="0 0 0" />
            <geometry>
                <mesh filename="package://babybot_description/meshes/imu_link.STL" />
            </geometry>
        </visual>
        <collision>
            <origin xyz="0 0 0" rpy="0 0 0" />
            <geometry>
                <mesh filename="package://babybot_description/meshes/imu_link.STL" />
            </geometry>
        </collision>
    </link>
      
    <joint name="imu_joint" type="fixed">
        <origin xyz="0 0 0.07" rpy="0 0 0" />
        <parent link="base_link" />
        <child link="imu_link" />
    </joint>

    <link name="laser_link">
      <inertial>
        <origin xyz="-0.011945780406062 -0.000381929217680526 -0.0170649378129477" rpy="0 0 0" />
        <mass value="0.073084435549317" />
        <inertia ixx="1.96074931730795E-05" ixy="-3.62091076640009E-07" ixz="4.28230084046735E-07"
                 iyy="2.40983835136327E-05" iyz="1.50180909250652E-08"
                 izz="4.14184164228595E-05" />
      </inertial>
      <visual>
        <origin xyz="0 0 0" rpy="0 0 0" />
        <geometry>
          <mesh filename="package://babybot_description/meshes/laser_link.STL" />
        </geometry>
      </visual>
      <collision>
        <origin xyz="0 0 0" rpy="0 0 0" />
        <geometry>
          <mesh filename="package://babybot_description/meshes/laser_link.STL" />
        </geometry>
      </collision>
    </link>

    <joint name="laser_joint" type="fixed">
      <origin xyz="-0.0050526 -0.0023221 0.1208" rpy="0 0 3.14" />
      <parent link="base_link" />
      <child link="laser_link" />
      <axis xyz="0 0 0" />
    </joint>
```
- Add ros plugin for laser and imu links in the bottom of "babybot_gazebo.xacro"
```
    <gazebo reference="imu_link">
        <material>Gazebo/Red</material>
        <sensor name="imu" type="imu">
            <always_on>true</always_on>
            <update_rate>100</update_rate>
            <imu>
                <angular_velocity>
                    <x>
                        <noise type="gaussian">
                            <mean>0.0</mean>
                            <stddev>2e-4</stddev>
                        </noise>
                    </x>
                    <y>
                        <noise type="gaussian">
                            <mean>0.0</mean>
                            <stddev>2e-4</stddev>
                        </noise>
                    </y>
                    <z>
                        <noise type="gaussian">
                            <mean>0.0</mean>
                            <stddev>2e-4</stddev>
                        </noise>
                    </z>
                </angular_velocity>
                <linear_acceleration>
                    <x>
                        <noise type="gaussian">
                            <mean>0.0</mean>
                            <stddev>1.7e-2</stddev>
                        </noise>
                    </x>
                    <y>
                        <noise type="gaussian">
                            <mean>0.0</mean>
                            <stddev>1.7e-2</stddev>
                        </noise>
                    </y>
                    <z>
                        <noise type="gaussian">
                            <mean>0.0</mean>
                            <stddev>1.7e-2</stddev>
                        </noise>
                    </z>
                </linear_acceleration>
            </imu>
            <plugin name="imu" filename="libgazebo_ros_imu_sensor.so">
                <ros>
                    <remapping>/imu/out:=imu</remapping>
                </ros>
            </plugin>
        </sensor>
    </gazebo>

    <gazebo reference="laser_link">
        <material>Gazebo/Red</material>
        <sensor name="laser" type="ray">
            <pose> 0 0 0 0 0 0 </pose>
            <visualize>true</visualize>
            <update_rate>10</update_rate>
            <ray> 
                <scan>
                    <horizontal>
                        <samples>360</samples>
                        <min_angle>-3.14</min_angle>
                        <max_angle>3.14</max_angle>
                    </horizontal>
                </scan>
                <range>
                    <min>0.3</min>
                    <max>12</max>
                </range>
            </ray>
            <plugin name="laser" filename="libgazebo_ros_ray_sensor.so">
                <ros>
                    <remapping>~/out:=scan</remapping>
                </ros>
                <output_type>sensor_msgs/LaserScan</output_type>
                <frame_name>laser_link</frame_name>
            </plugin>
        </sensor>
    </gazebo>
```
- Colcon build the package and source the setup.bash
- Launch Gazebo Simulation with turtlebot3_world.world and spawn the robot at (x: -2.0, y: -0.5)
- Terminal 1:
```
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro `ros2 pkg prefix --share babybot_description`/urdf/babybot.urdf.xacro)"
```
- Terminal 2:
```
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:$HOME/dev_ws/install/babybot_description/share
ros2 launch gazebo_ros gazebo.launch.py world:=`ros2 pkg prefix --share turtlebot3_gazebo`/worlds/turtlebot3_world.world
```
- Terminal 3:
```
ros2 run gazebo_ros spawn_entity.py -topic robot_description -entity babybot_robot -x -2.0 -y -0.5
```
- Terminal 4:
```
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "linear:
  x: 0.08
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.0"
```
#### 6. Launch file for BabyBot in Gazebo
- Create a launch file "gazebo.launch.py" in "launch" folder
- Add below content to the "gazebo.launch.py" file
```
import os
from os import pathsep
from ament_index_python.packages import get_package_share_directory,get_package_prefix

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,SetEnvironmentVariable,IncludeLaunchDescription
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    
    # Finds the folder where your package's non-executable files (URDFs, meshes, launch files) are installed.
    # Finds the root of the "install" directory for that package. This is used to backtrack and find the broader share folder.
    babybot_description = get_package_share_directory("babybot_description")
    babybot_description_prefix=get_package_prefix("babybot_description")

    # Constructing the Model Path
    model_path= '/usr/share/gazebo-11/models'
    model_path += pathsep + os.path.join(babybot_description_prefix,"share")

    # Setting the Environment Variable
    env_variable=SetEnvironmentVariable("GAZEBO_MODEL_PATH",model_path)

    # declare model argument
    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(babybot_description,"urdf","babybot.urdf.xacro"),
        description="path to babybot urdf file"
    )

    # xacro and read the urdf
    robot_description = ParameterValue(Command(["xacro ",LaunchConfiguration("model")]),value_type=str)
    
    # publish robot description
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]
    )

    # Locate the gazebo_ros package
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')

    # Define default world file path 
    default_world_path = os.path.join(
        get_package_share_directory('turtlebot3_gazebo'),
        'worlds',
        'turtlebot3_world.world'
    )

    # declare world argument
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world_path,
        description='Full path to the world file to load'
    )

    # Include Gazebo's gzserver launch file
    start_gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': LaunchConfiguration('world')}.items()
    )

    # Include Gazebo's gzclient launch file
    start_gazebo_client=IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory("gazebo_ros"),"launch","gzclient.launch.py"
    )))

    # Spawn babybot
    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-entity","babybot_robot","-topic","robot_description","-x","-2.0","-y","-0.5"],
        output="screen"
    )

    return LaunchDescription([
        env_variable,
        world_arg,
        model_arg,
        robot_state_publisher,
        start_gazebo_server,
        start_gazebo_client,
        spawn_robot
    ])
```
- Colcon build the package and source the setup.bash
```
ros2 launch babybot_description gazebo.launch.py
```

### BabyBot Hardware Interface Controller
- Install the dependency packages
```
udo apt install libserial-dev
```
- Create new "babybot_ros2_control.xacro" file in urdf
```
<?xml version="1.0"?>
<robot name="babybot" xmlns:xacro="http://www.ros.org/wiki/xacro">

    <ros2_control name="GazeboSystem" type="system">
        <hardware>
            <plugin>babybot_firmware/BabybotInterface</plugin>
            <param name="port">/dev/ttyACM0</param>
        </hardware>       

        <joint name="wheel_left_joint">
            <!-- set PWM value range from -1 to 1 -->
            <command_interface name="velocity">
                <param name="min">-1</param>
                <param name="max">1</param>
            </command_interface>
            <state_interface name="position"/>
            <state_interface name="velocity"/>
        </joint>

        <joint name="wheel_right_joint">
            <!-- set PWM value range from -1 to 1 -->
            <command_interface name="velocity">
                <param name="min">-1</param>
                <param name="max">1</param>
            </command_interface>
            <state_interface name="position"/>
            <state_interface name="velocity"/>
        </joint>
    </ros2_control>
    
</robot>
```
- Update "babybot.urdf.xacro" in urdf
```
    <!-- real robot -->
    <xacro:unless value="$(arg is_sim)">
        <xacro:include filename="$(find babybot_description)/urdf/babybot_ros2_control.xacro"/>
    </xacro:unless>
```
- Create new "babybot_firmware" package
```
cd ~/dev_ws/src
ros2 pkg create babybot_firmware
```
- Create the header file "babybot_interface.hpp" in the include/babybot_firmware folder
```
#ifndef BABYBOT_INTERFACE_HPP_
#define BABYBOT_INTERFACE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <libserial/SerialPort.h>

#include <vector>
#include <string>

namespace babybot_firmware
{
    using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
    
    class BabybotInterface : public hardware_interface::SystemInterface 
    {
        public:
            BabybotInterface();
            virtual ~BabybotInterface();

            virtual CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
            virtual CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
            virtual CallbackReturn on_init(const hardware_interface::HardwareInfo & hardware_info) override;

            virtual std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
            virtual std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
            virtual hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
            virtual hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;
            
        private:
            LibSerial::SerialPort arduino_;

            std::string port_;
            std::vector<double> velocity_commands_;
            std::vector<double> position_states_;
            std::vector<double> velocity_states_;

            rclcpp::Time last_run_;
    };
}

#endif
```
- Create "babybot_interface.cpp" file in src folder
```
#include "babybot_firmware/babybot_interface.hpp"
#include <hardware_interface/types/hardware_interface_type_values.hpp>

namespace babybot_firmware
{
    BabybotInterface::BabybotInterface()
    {

    }

    BabybotInterface::~BabybotInterface()
    {
        /*
        Babybot Destructor - if arduino port is opened, then close it
        */
        if (arduino_.IsOpen())
        {
            try
            {
                arduino_.Close();
            }
            catch (...)
            {
                RCLCPP_FATAL_STREAM(rclcpp::get_logger("BabybotInterface"),"Something wen wrong while closing the connection with port "<< port_);
            }

        }
    }

    /*
    Initialize serial port to Arduino
    */
    CallbackReturn BabybotInterface::on_init(const hardware_interface::HardwareInfo & hardware_info)
    {
        CallbackReturn result = hardware_interface::SystemInterface::on_init(hardware_info);
        if(result != CallbackReturn::SUCCESS)
        {
            return result;
        }
        try
        {
            port_=info_.hardware_parameters.at("port");
        }
        catch(const std::out_of_range &e)
        {
            RCLCPP_FATAL(rclcpp::get_logger("BabybotInterface"),"No Serial Port Provided! Aborting");
            return CallbackReturn::FAILURE;
        }

        velocity_commands_.reserve(info_.joints.size());
        position_states_.reserve(info_.joints.size());
        velocity_states_.reserve(info_.joints.size());
        last_run_ = rclcpp::Clock().now();

        return CallbackReturn::SUCCESS;
        
    }

    /*
    position state and velocity state
    */
    std::vector<hardware_interface::StateInterface>BabybotInterface::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;
        for (size_t i = 0; i < info_.joints.size(); i++)
        {
            state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name,
                hardware_interface::HW_IF_POSITION, &position_states_[i]));
            state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name,
                hardware_interface::HW_IF_VELOCITY, &velocity_states_[i]));
        }
        return state_interfaces;
    }

    /*
    the command_interface 
    */
    std::vector<hardware_interface::CommandInterface> BabybotInterface::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;
        for (size_t i = 0; i < info_.joints.size(); i++)
        {
            command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[i].name,
                hardware_interface::HW_IF_VELOCITY, &velocity_commands_[i]));
        }
        return command_interfaces;
         
    }

    /*
    initialize commands, positions and velocity, set the serial baudrate 
    */
    CallbackReturn BabybotInterface::on_activate(const rclcpp_lifecycle::State &previous_state)
    {
        RCLCPP_INFO(rclcpp::get_logger("BabybotInterface"), "Starting robot hardware...");
        velocity_commands_ = {0.0, 0.0};
        position_states_ = {0.0, 0.0};
        velocity_states_ = {0.0, 0.0};

        try
        {
            arduino_.Open(port_);
            arduino_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
        }
        catch(...)
        {
            RCLCPP_FATAL_STREAM(rclcpp::get_logger("BabybotInterface"),"Something wen wrong while closing the connection with port "<< port_);
            return CallbackReturn::FAILURE;
        }

        RCLCPP_INFO(rclcpp::get_logger("BabybotInterface"), "Hardware started, ready to take commands");
        return CallbackReturn::SUCCESS;
    }

    /*
    deactivate serial port 
    */
    CallbackReturn BabybotInterface::on_deactivate(const rclcpp_lifecycle::State &previous_state)
    {
        
        RCLCPP_INFO(rclcpp::get_logger("BabybotInterface"), "Stopping robot hardware...");
        if (arduino_.IsOpen())
        {
            try
            {
                arduino_.Close();
            }
            catch(...)
            {
                RCLCPP_FATAL_STREAM(rclcpp::get_logger("BabyotInterface"),"Something wen wrong while closing the connection with port "<< port_);
                return CallbackReturn::FAILURE;
            }

        }
    }

    /*
    read the wheel encoder reading, store in the velocity, position arrays 
    */
    hardware_interface::return_type BabybotInterface::read(const rclcpp::Time & time, const rclcpp::Duration & period)
    {
        if(arduino_.IsDataAvailable())
        {
            auto dt=(rclcpp::Clock().now() - last_run_).seconds();
            std::string message;
            arduino_.ReadLine(message);
            std::stringstream ss(message);
            std::string res;
            int multiplier =1;
            while (std::getline(ss, res, ','))
            {
                multiplier = res.at(1) == 'p' ? 1 : -1;
                if(res.at(0) == 'r')
                {
                    velocity_states_.at(0) = multiplier * std::stod(res.substr(2,res.size()));
                    position_states_.at(0) += velocity_states_.at(0) * dt;
                }
                else if (res.at(0) == 'l')
                {
                    velocity_states_.at(1) = multiplier * std::stod(res.substr(2,res.size()));
                    position_states_.at(1) += velocity_states_.at(1) * dt;    
                }
            }
            last_run_ = rclcpp::Clock().now();
        }
        return hardware_interface::return_type::OK;
    }

    /*
    write the PMW to serial
    */
    hardware_interface::return_type BabybotInterface::write(const rclcpp::Time & time, const rclcpp::Duration & period)
    {
        std::stringstream message_stream;
        char right_wheel_sign = velocity_commands_.at(0) >= 0 ? 'p' : 'n';
        char left_wheel_sign = velocity_commands_.at(1) >= 0 ? 'p' : 'n';
        std::string compensate_zeros_right = "";
        std::string compensate_zeros_left = "";

        if ( std::abs(velocity_commands_.at(0)) < 10.0 )
        {
            compensate_zeros_right = "0";
        }
        else
        {
            compensate_zeros_right = "";
        }

        if ( std::abs(velocity_commands_.at(1)) < 10.0 )
        {
            compensate_zeros_left = "0";
        }
        else
        {
            compensate_zeros_left = "";
        }

        message_stream << std::fixed << std::setprecision(2) << "r" << right_wheel_sign << compensate_zeros_right << std::abs(velocity_commands_.at(0)) <<
            ",l" << left_wheel_sign << compensate_zeros_left << std::abs(velocity_commands_.at(1)) << ",";

        try
        {
            arduino_.Write(message_stream.str());
        }
        catch(...)
        {
            RCLCPP_ERROR_STREAM(rclcpp::get_logger("BabybotInterface"),"Something went wrong while sending the message" << 
                message_stream.str() << " on the port " << port_ );
            return hardware_interface::return_type::ERROR;
        }
        
        return hardware_interface::return_type::OK;
    }
        
}

/*
export the babybot_firmware plugin 
*/
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(babybot_firmware::BabybotInterface, hardware_interface::SystemInterface)
```
- Setup the plugin xml file
- Create "babybot_interface.xml" in the package
```
<library path = "babybot_firmware">
    <class name="babybot_firmware/BabybotInterface" 
           type="babybot_firmware::BabybotInterface"
           base_class_type="hardware_interface::SystemInterface">
        <description>
            Babybot hardware interface
        </description>
    </class>
</library>
```
- Update "CMakeLists.txt" file for the package
- Dependency packages required, instruction to compile and install
```
find_package(rclpy REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)


pkg_check_modules(SERIAL libserial)

# for babybot firmware
add_library(${PROJECT_NAME} SHARED
  src/babybot_interface.cpp  
)
target_include_directories(${PROJECT_NAME} PRIVATE
  include 
  "${SERIAL_INCLUDE_DIRS}"
)
target_link_libraries(${PROJECT_NAME} "${SERIAL_LDFLAGS}")
ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(hardware_interface babybot_interface.xml)


# Install include, library, launch
install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib
)
install(
  DIRECTORY include
  DESTINATION include
)
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Export include, library, dependency
ament_export_include_directories(
  include
)
ament_export_libraries(
  ${PROJECT_NAME}
)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)
```
Update package.xml on the dependency packages
```
  <depend>rclpy</depend>
  <depend>rclcpp</depend>
  <depend>std_msgs</depend>
  <depend>libserial-dev</depend>
  <depend>hardware_interface</depend>
  <depend>rclcpp_lifecycle</depend>
  <depend>pluginlib</depend>

  <exec_depend>python3-serial</exec_depend>
```
- Create a "config" folder
- Create "babybot_controllers.yaml" file in the config folder
- Define the controller to replace the Gazebo Differential Driver
```
controller_manager:
  ros__parameters:
    update_rate: 100
    # Need to turn off the sim_time if using real robot
    # use_sim_time: true

    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

    diffdrive_controller:
      type: diff_drive_controller/DiffDriveController

diffdrive_controller:
  ros__parameters:
    type: diff_drive_controller/DiffDriveController
    use_stamped_vel: true
    left_wheel_names: ["wheel_left_joint"]
    right_wheel_names: ["wheel_right_joint"]
    publish_rate: 50.0
    pose_covariance_diagonal: [0.001,0.001,1.0e-3,1.0e-3,1.0e-3,0.01]
    twist_covariance_diagonal: [0.001,0.001,1.0e-3,1.0e-3,1.0e-3,0.01]

    wheel_radius: 0.033
    wheel_separation: 0.17
    left_wheel_radius_multiplier: 1.0
    right_wheel_radius_multiplier: 1.0
    wheel_separation_multiplier: 1.0

    cmd_vel_timeout: 0.25
    odom_frame_id: odom
    base_frame_id: base_footprint
    publish_limited_velocity: true
    publish_wheel_data: true
    enable_odom_tf: true
    
    linear:
      x: 
        has_velocity_limits: true
        max_velocity: 1.0
        min_velocity: -0.5
        has_acceleration_limits: true
        max_acceleration: 0.8
        min_acceleration: -0.4
        has_jerk_limits: false

    angular:
      z:
        has_velocity_limits: true
        max_velocity: 1.7
        min_velocity: -1.7
        has_acceleration_limits: true
        max_acceleration: 1.5
        min_acceleration: -1.5
        has_jerk_limits: false
```
- Create a "launch" folder
- Create "babybot_interface.launch.py" file in the launch folder
- Define the sequence of nodes and controller to launch, the controller manager get the configuration parameters from babybot_controllers.yaml
```
import os
from launch import LaunchDescription
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    babybot_description = get_package_share_directory("babybot_description")

    # publish the urdf in real robot mode (is_sim = False)
    # gazebo run in simulation mode (default is_sim = True)
    robot_description = ParameterValue(Command([
            "xacro ",
            os.path.join(babybot_description,"urdf","babybot.urdf.xacro"),
            " is_sim:=False"
        ]), 
        value_type=str
    )
    
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description,
            "use_sim_time": False},
            os.path.join(
                get_package_share_directory("babybot_firmware"),
                "config",
                "babybot_controllers.yaml"
            )
        ],
        remappings=[
            ("~/robot_description", "/robot_description"),
            ("/diffdrive_controller/cmd_vel", "/cmd_vel"),
            ("/diffdrive_controller/odom", "/odom"),
        ],
        output="screen"
    )

    wheel_radius_arg=DeclareLaunchArgument(
        "wheel_radius",
        default_value="0.033"
    )

    wheel_separation_arg=DeclareLaunchArgument(
        "wheel_separation",
        default_value="0.17"
    )

    wheel_radius=LaunchConfiguration("wheel_radius")
    wheel_separation=LaunchConfiguration("wheel_separation")
    
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager"
        ]
    )

    diffdrive_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diffdrive_controller",
            "--controller-manager",
            "/controller_manager"
        ]
    )


    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager,

        wheel_radius_arg,
        wheel_separation_arg,
        joint_state_broadcaster_spawner,
        diffdrive_controller
    ])
```


- Launch the Babybot controller
```
ros2 launch babybot_firmware babybot_interface.launch.py
```
#### Setup USB Device in WSL
- Check the USB device list
```
usbipd list
```
- Bind and share the USB device 
```
usbipd bind --busid <busid>
```
- Attach the USB device in WSL
```
usbipd attach --wsl <wsl-distribution-name> --busid <busid>
```
- Give permission access to the USB device (e.g. /dev/ttyACM0)
```
sudo chmod 777 /dev/ttyACM0
```
- Alternatively, give user permission access to the USB device (e.g. /dev/ttyACM0)
```
sudo usermod -aG input $USER
```
### Setup Joystick Controller
- Install "ros-humble-joy-linux" and "ros-humble-joy-teleop" packages
```
sudo apt install -y ros-humble-joy-linux
sudo apt install -y ros-humble-joy-teleop
```
- Launch the Joystick Node
```
ros2 run joy_linux joy_linux_node --ros-args -p dev:=/dev/input/js0
```
- Echo the topic 
```
ros2 topic echo /joy
```
### Integrate with BabyBot in Gazebo Simulation
- Create a "babybot_controller" package
```
cd ~/dev_ws/src
ros2 pkg create babybot_controller
```
- Create a "config" folder in the "babybot_controller" package
- Create a "joy_config.yaml" file
```
joystick:
  ros__parameters:
    dev: /dev/input/js0
    deadzone: 0.1 
    autorepeat_rate: 20.0 
    coalesce_interval: 0.001 
```
- Create a "joy_teleop_diffdrive.yaml" file
```
joy_teleop:
  ros__parameters:
    move:
      type: topic
      interface_type: geometry_msgs/msg/TwistStamped
      topic_name: /cmd_vel

      deadman_buttons: [5]

      axis_mappings:
        twist-linear-x:
          axis: 1
          scale: 1.0
          offset: 0.0
        twist-angular-z:
          axis: 0
          scale: 1.0
          offset: 0.0
```
- Create a "launch" folder in the "babybot_controller" package
- Create a "joystick_teleop.launch.py" file
```
from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():

    joy_node=Node(
        package="joy_linux",
        executable="joy_linux_node",
        name="joystick",
        parameters=[os.path.join(get_package_share_directory("babybot_controller"),"config","joy_config.yaml")]
    )

    joy_teleop = Node(
        package="joy_teleop",
        executable="joy_teleop",
        parameters=[os.path.join(get_package_share_directory("babybot_controller"),"config","joy_teleop_diffdrive.yaml")]
    )

    return LaunchDescription([
        joy_node,
        joy_teleop
    ])
```
- Update CMakeLists.txt
```
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
```
### SLAM in Gazebo Simulation
- Terminal 1:
```
ros2 launch babybot_description gazebo.launch.py
```
- Terminal 2:
```
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```
- Terminal 3:
- Point the fixed frame to /map
- Add map plugin, point to /map topic, Durability: Transient Local
- Add tp plugin, turn on the /tp topic
```
rviz2 --ros-args -p use_sim_time:=true
```
- Terminal 4:
```
ros2 launch babybot_controller joystick_teleop.launch.py
```
- Terminal 5:
```
ros2 run nav2_map_server map_saver_cli -f ~/map
```
### Navigation in Gazebo Simulation
- Terminal 1:
```
ros2 launch babybot_description gazebo.launch.py
```
- Terminal 2:
```
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True autostart:=True map:=$HOME/my_map.yaml
```
- Terminal 3:
```
ros2 launch nav2_bringup rviz_launch.py use_sim_time:=true
```
### Setup IMU
- Install dependency packages
```
sudo apt install python3-pip
pip install smbus
```
- Create "babybot_firmware" in the folder "babybot_firmware"
- Create a "mpu6050_driver.py" in the newly created folder
```
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import smbus

## pip install smbus

PWR_MGMT_1   = 0x6B
SMPLRT_DIV   = 0x19
CONFIG       = 0x1A
GYRO_CONFIG  = 0x1B
INT_ENABLE   = 0x38
ACCEL_XOUT_H = 0x3B
ACCEL_YOUT_H = 0x3D
ACCEL_ZOUT_H = 0x3F
GYRO_XOUT_H  = 0x43
GYRO_YOUT_H  = 0x45
GYRO_ZOUT_H  = 0x47
DEVICE_ADDRESS = 0x68


class MPU6050_Driver(Node):
    def __init__(self):
        super().__init__("mpu6050_driver")
        self.pub_ = self.create_publisher(Imu, "/imu",10)
        
        self.imu_msg_ = Imu()
        self.imu_msg_.header.frame_id = "base_footprint"
        self.is_connected_ = False
        self.init_i2c()

        self.frequency_ = 0.01
        self.timer_ = self.create_timer(self.frequency_, self.timerCallback)

    def timerCallback(self):
        try:
            if not self.is_connected_:
                self.init_i2c()
            
            acc_x = self.read_raw_data(ACCEL_XOUT_H)
            acc_y = self.read_raw_data(ACCEL_YOUT_H)
            acc_z = self.read_raw_data(ACCEL_ZOUT_H)

            gyro_x = self.read_raw_data(GYRO_XOUT_H)
            gyro_y = self.read_raw_data(GYRO_YOUT_H)
            gyro_z = self.read_raw_data(GYRO_ZOUT_H)

            self.imu_msg_.linear_acceleration.x = acc_x / 1670.13
            self.imu_msg_.linear_acceleration.y = acc_y / 1670.13
            self.imu_msg_.linear_acceleration.z = acc_z / 1670.13
            self.imu_msg_.angular_velocity.x = gyro_x / 7509.55
            self.imu_msg_.angular_velocity.y = gyro_y / 7509.55
            self.imu_msg_.angular_velocity.z = gyro_z / 7509.55
            self.imu_msg_.header.stamp = self.get_clock().now().to_msg()

            self.pub_.publish(self.imu_msg_)
        except OSError:
            self.is_connected_ = False

    def init_i2c(self):
        try:
            self.bus_ = smbus.SMBus(1)
            self.bus_.write_byte_data(DEVICE_ADDRESS, SMPLRT_DIV, 7)
            self.bus_.write_byte_data(DEVICE_ADDRESS, PWR_MGMT_1, 1)
            self.bus_.write_byte_data(DEVICE_ADDRESS, CONFIG, 0)
            self.bus_.write_byte_data(DEVICE_ADDRESS, GYRO_CONFIG, 24)
            self.bus_.write_byte_data(DEVICE_ADDRESS, INT_ENABLE, 1)
            self.is_connected_ = True
        except OSError:
            self.is_connected_ = False

    def read_raw_data(self, addr):
        high = self.bus_.read_byte_data(DEVICE_ADDRESS, addr)
        low = self.bus_.read_byte_data(DEVICE_ADDRESS, addr+1)

        value = ( (high<<8) | low )
        if value > 32768:
            value = value -65536

        return value

def main():
    rclpy.init()

    mpu6050_driver = MPU6050_Driver()
    rclpy.spin(mpu6050_driver)

    mpu6050_driver.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```
- Update CMakeLists.txt
```
# for python imu
ament_python_install_package(${PROJECT_NAME}) 

install(PROGRAMS
  ${PROJECT_NAME}/mpu6050_driver.py
  DESTINATION lib/${PROJECT_NAME}
)
```
- Create a "babybot_bringup.launch.py" file in the launch folder
```
import os
from launch import LaunchDescription
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    babybot_description = get_package_share_directory("babybot_description")

    # publish the urdf in real robot mode (is_sim = False)
    # gazebo run in simulation mode (default is_sim = True)
    robot_description = ParameterValue(Command([
            "xacro ",
            os.path.join(babybot_description,"urdf","babybot.urdf.xacro"),
            " is_sim:=False"
        ]), 
        value_type=str
    )
    
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description,
            "use_sim_time": False},
            os.path.join(
                get_package_share_directory("babybot_firmware"),
                "config",
                "babybot_controllers.yaml"
            )
        ],
        remappings=[
            ("~/robot_description", "/robot_description"),
            ("/diffdrive_controller/cmd_vel", "/cmd_vel"),
            ("/diffdrive_controller/odom", "/odom"),
        ],
        output="screen"
    )

    wheel_radius_arg=DeclareLaunchArgument(
        "wheel_radius",
        default_value="0.033"
    )

    wheel_separation_arg=DeclareLaunchArgument(
        "wheel_separation",
        default_value="0.17"
    )

    wheel_radius=LaunchConfiguration("wheel_radius")
    wheel_separation=LaunchConfiguration("wheel_separation")
    
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager"
        ]
    )

    diffdrive_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diffdrive_controller",
            "--controller-manager",
            "/controller_manager"
        ]
    )

    imu_driver_node = Node(
        package="babybot_firmware",
        executable="mpu6050_driver.py"
    )

    yd_laser_driver = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("ydlidar_ros2_driver"),
            "launch",
            "ydlidar_launch.py"
        )
    )


    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager,

        wheel_radius_arg,
        wheel_separation_arg,
        joint_state_broadcaster_spawner,
        diffdrive_controller,
        
        imu_driver_node,
        yd_laser_driver,
    ])
```

Joystick with TimeStamp (geometry_msgs/msg/TwistStamped)
```
joy_teleop:
  ros__parameters:
    move:
      type: topic
      interface_type: geometry_msgs/msg/TwistStamped
      topic_name: diffdrive_controller/cmd_vel

      deadman_buttons: [5]

      axis_mappings:
        twist-linear-x:
          axis: 1
          scale: 1.0
          offset: 0.0
        twist-angular-z:
          axis: 0
          scale: 1.0
          offset: 0.0
```
Joystick without TimeStamp (geometry_msgs/msg/Twist), also need to turn off the 'use_stamped_vel: true' in diffdrive_controller
```
joy_teleop:
  ros__parameters:
    move:
      type: topic
      interface_type: geometry_msgs/msg/Twist
      topic_name: /cmd_vel

      deadman_buttons: [5]

      axis_mappings:
        linear-x:
          axis: 1
          scale: 0.3
          offset: 0.0
        angular-z:
          axis: 0
          scale: 1.0
          offset: 0.0
```
set 'use_stamped_vel' to false
```
diffdrive_controller:
  ros__parameters:
    type: diff_drive_controller/DiffDriveController
    use_stamped_vel: false
```

### Design Hardwawre Interface with Arduino Nano

### Bring Up BabyBot

# Rasberry Pi Setup

Install ROS and dependency packages
```
sudo chmod 777 ros2-humble-base-main.sh
./ros2-humble-base-main.sh
```

Customize Setting to setup the wifi
- Connect up Raspberry Pi to TV monitor, keyboard, mouse.
- Boot up the into Ubuntu, to obtain the IP address
```
ip addr
```

Enable password login through ssh, edit the /etc/ssh/sshd_config.d/50-cloud-init.conf
- Change the PasswordAuthentication from 'no' to 'yes'
```
sudo nano /etc/ssh/sshd_config.d/50-cloud-init.conf
```

Edit the /etc/apt/apt.conf.d/20auto-upgrades
- Disable Auto Update (prevent long wait for application update), to disable it, set the value '1' to '0'
```
sudo nano /etc/apt/apt.conf.d/20auto-upgrades
```

Disable Network Sleep, Suspend, Hibernate
```
sudo systemctl mask systemd-networkd-wait-online.service
sudo systemctl mask sleep.target suspend.target hibernate.target hybrid-sleep.target
```

(Optional) Edit /etc/netplan/50-cloud-init.yaml
```
sudo nano /etc/netplan/50-cloud-init.yaml
```
Configure Wifi, get the password "wpa_passphrase ros_public 0123456789"
```
network:
    ethernets:
        eth0:
            dhcp4: true
            optional: true
    version: 2
    wifis:
        renderer: networkd
        wlan0:
            access-points:
                ros_public:
                    password: 9fea575b6a0d4668c666a4b111d7784ca062496a4570715e0d5120714b9b3f90
                SSID:
                    password: xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
            dhcp4: true
            optional: true
```

# YDLidar Setup
- Install dependency
```
sudo apt install cmake pkg-config
sudo apt-get install python swig
sudo apt-get install python-pip
```
- Install YDLidar
```
cd ~
git clone https://github.com/YDLIDAR/YDLidar-SDK.git
cd YDLidar-SDK
mkdir build
cd build
cmake ..
make
sudo make install
```
# RPLidar Setup
- Install RPLidar
```
git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git
colcon build
```
# UDEV Setup
udev rule setup for Arduino nano and YDLidar
```
sudo nano /etc/udev/rules.d/90-babybot.rules
```
- Input the lines below
```
SUBSYSTEM=="tty", KERNEL=="ttyACM[0-9]*", ATTRS{idVendor}=="0843", ATTRS{idProduct}=="5740", MODE="0666", SYMLINK+="arduino"
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0777", SYMLINK+="ydlidar"
```
- restart the udev service
```
sudo udevadm control --reload-rules
sudo udevadm trigger
```

