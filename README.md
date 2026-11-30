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
- Create a 'urdf' folder in the package, then create a new file babybot.urdf.xacro to add below. The robot name is babybot.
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
- Update CMakeLists.txt to install 'urdf' folder. Add below lines to CMakeLists.txt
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
- Add 'RobotModel' and 'TF' to RViz. You need to set RobotModel 'Fixed Frame' to "base_footprint", "Description Topic" to "/robot_description",
- Fixed Frame: base_footprint_link
- Description Topic: /robot_description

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
