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

# ROS2 Building BabyBot

### URDF of BabyBot
#### 1. BabyBot URDF and Simulation in RViz
- Create a "urdf" folder in the babybot_description package, then create a new file babybot.urdf.xacro to add below. The robot name is babybot.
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
- Update CMakeLists.txt to install "urdf" folder. Add below lines to CMakeLists.txt
```
install(
   DIRECTORY urdf 
   DESTINATION share/${PROJECT_NAME}/
)
```
- Colcon build the package and source the setup.bash
- Launch it in ROS RViz using robot_state_publisher and joint_state_publisher_gui
Terminal 1:
```
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro `ros2 pkg prefix --share babybot_description`/urdf/babybot.urdf.xacro)"
```
Terminal 2:
```
ros2 run joint_state_publisher_gui joint_state_publisher_gui
```
Terminal 3:
```
ros2 run rviz2 rviz2
```
- Add "RobotModel" and "TF" to RViz. You need to set RobotModel "Fixed Frame" to "base_footprint", "Description Topic" to "/robot_description",
- Fixed Frame: base_footprint
- Description Topic: /robot_description


#### 2 RViz Configuration Setup and Saving

- Create "rviz" folder in the babybot_description package
- Save the RViz view/config to rviz folder, file name "display.rviz".

### 2.3: Launch file for autocar in RViz

> [!IMPORTANT]
> - It is good to run multiple nodes (robot_state_publisher, joint_state_publisher and rviz2) using a launch file.
> - Create a launch folder and autocar_display.launch, then launch it. 

1. Create a "launch" folder, then add "autocar_display.launch" file to the folder.
2. Add the "autocar_display.launch" content as below, save the file.
```
<launch>
    <let name="urdf_path" value="$(find-pkg-share autocar_description)/urdf/autocar.xacro" />
    <let name="rviz_path" value="$(find-pkg-share autocar_description)/rviz/autocar.rviz" />
    
    <node pkg="robot_state_publisher" exec="robot_state_publisher">
        <param name="robot_description" value="$(command 'xacro $(var urdf_path)')" />
    </node>

    <node pkg="joint_state_publisher_gui" exec="joint_state_publisher_gui" />

    <!--node pkg="rviz2" exec="rviz2" output="screen"/-->

    <node pkg="rviz2" exec="rviz2" output="screen"
        args="-d $(var rviz_path)" />
</launch>
```
3. Update "rviz" and "launch" in CMakeLists.txt
```
install (
  DIRECTORY urdf rviz launch
  DESTINATION share/${PROJECT_NAME}/

)
```
4. Colcon build and launch
```
ros2 launch autocar_description autocar_display.launch
```
### 2.4: autocar Differential Drive and Simulation in Gazebo
1. Create "common_properties.xacro" file in urdf folder, add below for inertial simulation.
```
<?xml version="1.0"?>

<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
    <xacro:macro name="box_inertia" params="m l w h xyz rpy">
        <inertial>
            <origin xyz="${xyz}" rpy="${rpy}" />
            <mass value="${m}" />
            <inertia ixx="${(m/12)*(h*h+l*l)}" ixy="0" ixz="0"
                iyy="${(m/12)*(w*w+l*l)}" iyz="0"
                izz="${(m/12)*(w*w+h*h)}" />
        </inertial>
    </xacro:macro>

    <xacro:macro name="sphere_inertia" params="m r xyz rpy">
        <inertial>
            <origin xyz="${xyz}" rpy="${rpy}" />
            <mass value="${m}" />
            <inertia ixx="${(2*m/5)*(r*r)}" ixy="0" ixz="0"
                iyy="${(2*m/5)*(r*r)}" iyz="0"
                izz="${(2*m/5)*(r*r)}" /> 
        </inertial>
    </xacro:macro>

    <xacro:macro name="cylinder_inertia" params="m r h xyz rpy">
        <inertial>
            <origin xyz="${xyz}" rpy="${rpy}" />
            <mass value="${m}" />
            <inertia ixx="${(m/12)*(3*r*r+h*h)}" ixy="0" ixz="0"
                iyy="${(m/12)*(3*r*r+h*h)}" iyz="0"
                izz="${(m/1)*(r*r)}" /> 
        </inertial>
    </xacro:macro>

</robot>
```
2. Add below lines to the respective links after "collision" tag. These help to simulate the moment of inertia in the real-world.
```
<xacro:box_inertia m="5.0" l="${base_length}" w="${base_width}" h="${base_height}" xyz="0 0 ${base_height/2.0}" rpy="0 0 0" />

<xacro:cylinder_inertia m="1.0" r="${wheel_radius}" h="${wheel_length}" xyz="0 0 0" rpy="${-pi/2.0} 0 0" />

<xacro:cylinder_inertia m="1.0" r="${wheel_radius}" h="${wheel_length}" xyz="0 0 0" rpy="${-pi/2.0} 0 0" />

<xacro:sphere_inertia m="0.5" r="${wheel_radius/2.0}" xyz="0 0 0" rpy="${-pi/2.0} 0 0" />
```
<img src="https://github.com/twming/ros2_master_tutorial/blob/main/img/collision_tag.png" alt="Inertia" width="600">

3. Create "gazebo.xacro" file, add below for Gazebo differential drive simulation. This will simulate two-wheel differential drive.
```
<?xml version="1.0"?>

<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
    <gazebo reference="base_link">
        <material>Gazebo/Green</material>
    </gazebo>

    <gazebo reference="right_wheel_link">
        <material>Gazebo/Blue</material>
    </gazebo>

    <gazebo reference="left_wheel_link">
        <material>Gazebo/Blue</material>
    </gazebo>

    <gazebo reference="caster_wheel_link">
        <material>Gazebo/Red</material>
        <mu1 value="0.1" />
        <mu2 value="0.1" />
    </gazebo>

    <gazebo>
        <plugin name="diff_drive_control" filename="libgazebo_ros_diff_drive.so">

            <!-- Update rate in Hz -->
            <update_rate>50</update_rate>

            <!-- wheels -->
            <left_joint>base_left_wheel_joint</left_joint>
            <right_joint>base_right_wheel_joint</right_joint>

            <!-- kinematics -->
            <wheel_separation>0.45</wheel_separation>
            <wheel_diameter>0.2</wheel_diameter>

            <!-- output -->
            <publish_odom>true</publish_odom>
            <publish_odom_tf>true</publish_odom_tf>
            <publish_wheel_tf>true</publish_wheel_tf>

            <odometry_topic>odom</odometry_topic>
            <odometry_frame>odom</odometry_frame>
            <robot_base_frame>base_footprint_link</robot_base_frame>

        </plugin>
    </gazebo>
</robot>
```
4. Before complete, we need to include both "common_properties.xacro" and "gazebo.xacro" in the "autocar.xacro" file.
```
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="autocar">
    <xacro:include filename="common_properties.xacro" />
    <xacro:include filename="gazebo.xacro" />
</robot>
```
5. Colcon build the package and source the setup.bash
6. Launch Gazebo Simulation

Terminal 1:
```
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro `ros2 pkg prefix --share autocar_description`/urdf/autocar.xacro)"
```
Terminal 2:
```
ros2 launch gazebo_ros gazebo.launch.py
```
Terminal 3:
```
ros2 run gazebo_ros spawn_entity.py -topic robot_description -entity my_robot
```
<img src="https://github.com/twming/ros2_master_tutorial/blob/main/img/gazebo.png" alt="Gazebo" width="600">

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

### 2.5: autocar Lidar and Imu Simulation in Gazebo
1. Add laser_link and imu_link to "autocar.xacro" file.
```
    <link name="laser_link">
        <visual>
            <geometry>
                <cylinder radius="0.02" length="0.01"/>
            </geometry>
            <origin xyz="0 0 0.005" rpy="0 0 0" />
            <material name="red"/>
        </visual>
        <collision>
            <geometry>
                <cylinder radius="0.01" length="0.01"/>
            </geometry>
        </collision>
        <xacro:cylinder_inertia m="0.1" r="0.05" h="0.04" xyz="0 0 0" rpy="0 0 0" />
    </link>

    <link name="imu_link">
        <visual>
            <geometry>
                <box size="0.01 0.01 0.005"/>
            </geometry>
            <origin xyz="0 0 0.015" rpy="0 0 0" />
            <material name="red"/>
        </visual>        
    </link>
```
2. Add base_laser_joint and imu_base_imu_joint to "autocar.xacro" file.
```
    <joint name="base_laser_joint" type="fixed">
        <parent link="base_link"/>
        <child link="laser_link"/>
        <origin xyz="${-base_length/3.0} 0 ${base_height}" rpy="0 0 0"/>
    </joint>
 
    <joint name="base_imu_joint" type="fixed">
        <parent link="base_link"/>
        <child link="imu_link"/>
        <origin xyz="0 0 -0.0025" rpy="0 0 0" />
    </joint>
```
3. Add color for laser and imu link in "gazebo.xacro".
```
    <gazebo reference="laser_link">
        <material>Gazebo/Red</material>
    </gazebo>
    
    <gazebo reference="imu_link">
        <material>Gazebo/Red</material>
    </gazebo>
```
4. Add ros plugin for laser and imu link in "gazebo.xacro"
```
    <gazebo reference="laser_link">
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
                <output_type>sensor_msgs/LaserScan</output_type>
                <frame_name>laser_link</frame_name>
            </plugin>
        </sensor>
    </gazebo>

    <gazebo reference="imu_link">
        <sensor name="imu_sensor" type="imu">
            <always_on>true</always_on>
            <update_rate>100</update_rate>
            <visualize>true</visualize>
            <imu>
                <angular_velocity>
                    <x>
                        <noise type="gaussian"><mean>0.0</mean><stddev>2e-4</stddev><bias_mean>0.0000075</bias_mean><bias_stddev>0.0000008</bias_stddev></noise>
                    </x>
                    <y>
                        <noise type="gaussian"><mean>0.0</mean><stddev>2e-4</stddev><bias_mean>0.0000075</bias_mean><bias_stddev>0.0000008</bias_stddev></noise>
                    </y>
                    <z>
                        <noise type="gaussian"><mean>0.0</mean><stddev>2e-4</stddev><bias_mean>0.0000075</bias_mean><bias_stddev>0.0000008</bias_stddev></noise>
                    </z>
                </angular_velocity>
                <linear_acceleration>
                    <x>
                        <noise type="gaussian"><mean>0.0</mean><stddev>1.7e-2</stddev><bias_mean>0.1</bias_mean><bias_stddev>0.001</bias_stddev></noise>
                    </x>
                    <y>
                        <noise type="gaussian"><mean>0.0</mean><stddev>1.7e-2</stddev><bias_mean>0.1</bias_mean><bias_stddev>0.001</bias_stddev></noise>
                    </y>
                    <z>
                        <noise type="gaussian"><mean>0.0</mean><stddev>1.7e-2</stddev><bias_mean>0.1</bias_mean><bias_stddev>0.001</bias_stddev></noise>
                    </z>
                </linear_acceleration>
            </imu>
            <plugin name="imu" filename="libgazebo_ros_imu_sensor.so">
                <initial_orientation_as_reference>false</initial_orientation_as_reference>
            </plugin>
        </sensor>
    </gazebo>
```
5. Launch Gazebo Simulation with turtlebot3_world.world


Terminal 1:
```
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro `ros2 pkg prefix --share autocar_description`/urdf/autocar.xacro)"
```
Terminal 2:
```
ros2 launch gazebo_ros gazebo.launch.py world:=/opt/ros/humble/share/turtlebot3_gazebo/worlds/turtlebot3_world.world
```
Terminal 3:
```
ros2 run gazebo_ros spawn_entity.py -topic robot_description -entity my_robot -x -2.0 -y -0.5
```
6. Move the robot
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
### 2.6 Launch file for autocar in Gazebo
> [!IMPORTANT]
> - create a launch file "autocar_gazebo.launch"

```
<launch>
    <let name="urdf_path" value="$(find-pkg-share autocar_description)/urdf/autocar.xacro" />

    <node pkg="robot_state_publisher" exec="robot_state_publisher">
        <param name="robot_description" value="$(command 'xacro $(var urdf_path)')" />
    </node>

    <include file="$(find-pkg-share gazebo_ros)/launch/gazebo.launch.py">
        <arg name="world" value="$(find-pkg-share turtlebot3_gazebo)/worlds/turtlebot3_world.world" />
    </include>
    
    <node pkg="gazebo_ros" exec="spawn_entity.py"
        args=" -topic robot_description -entity my_robot -x -2.0 -y -0.5" />

</launch>
```
> [!TIP]
> You have learn how to teleop the turtlebot3, use the turtlebot3_teleop to move it.
___



### Control in Gazebo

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
