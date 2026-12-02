#!/usr/bin/env bash
# Install ROS 2 Humble + TurtleBot3 in WSL (Ubuntu 22.04) and set up ~/.bashrc.
# Run as your normal user (not with sudo):  bash wsl_install_humble.sh
set -e

# ---- Settings Environment Variables ----------------------------------
ROS_DOMAIN_ID_VALUE=30
TURTLEBOT3_MODEL_VALUE=burger      # burger | waffle | waffle_pi
LDS_MODEL_VALUE=LDS-01             # LDS-01 | LDS-02
# ----------------------------------------------------------------------

if [ "$(id -u)" -eq 0 ]; then
  echo "Run this as your normal user, not root/sudo (it edits your ~/.bashrc)." >&2
  exit 1
fi

BASHRC="$HOME/.bashrc"
UBUNTU_CODENAME=$(. /etc/os-release && echo "$UBUNTU_CODENAME")

# ---- ROS 2 apt repository and packages -----------------------------
sudo apt update
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu ${UBUNTU_CODENAME} main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools \
  ros-humble-joint-state-publisher-gui ros-humble-robot-state-publisher ros-humble-xacro \
  ros-humble-turtlebot3 ros-humble-turtlebot3-simulations

# ---- ~/.bashrc environment -----------------------------------------
touch "$BASHRC"
cp "$BASHRC" "$BASHRC.bak.$(date +%Y%m%d%H%M%S)"

# Remove the managed block from an earlier run (it is re-added at the end).
sed -i '/^# >>> ros2_daemon_up >>>$/,/^# <<< ros2_daemon_up <<<$/d' "$BASHRC"

add_source() {   # append a 'source' line only if missing
  grep -qxF "$1" "$BASHRC" || echo "$1" >> "$BASHRC"
}
set_export() {   # replace any existing 'export NAME=...' line, then append
  sed -i "/^export $1=/d" "$BASHRC"
  echo "export $1=$2" >> "$BASHRC"
}

add_source 'source /opt/ros/humble/setup.bash'
add_source 'source /usr/share/gazebo/setup.sh'
set_export ROS_DOMAIN_ID    "$ROS_DOMAIN_ID_VALUE"
set_export TURTLEBOT3_MODEL "$TURTLEBOT3_MODEL_VALUE"
set_export LDS_MODEL        "$LDS_MODEL_VALUE"

# ---- ros2 daemon workaround for WSL mirrored mode ------------------
cat >> "$BASHRC" <<'EOF'
# >>> ros2_daemon_up >>>
ros2_daemon_up() {
  local port=$((11511 + ${ROS_DOMAIN_ID:-0}))
  if ! ss -ltn | grep -q "127.0.0.1:$port "; then
    setsid nohup python3 -c "import sys;from ros2cli.daemon import main;sys.argv=['_ros2_daemon','--rmw-implementation','${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}','--ros-domain-id','${ROS_DOMAIN_ID:-0}'];main()" >/dev/null 2>&1 </dev/null &
    sleep 1
  fi
}
ros2_daemon_up
# <<< ros2_daemon_up <<<
EOF

cat <<EOF

Done. ROS 2 Humble installed and ~/.bashrc updated:
  ROS_DOMAIN_ID=$ROS_DOMAIN_ID_VALUE  TURTLEBOT3_MODEL=$TURTLEBOT3_MODEL_VALUE  LDS_MODEL=$LDS_MODEL_VALUE
Open a new terminal (or run: source ~/.bashrc), then test with: ros2 topic list
EOF
