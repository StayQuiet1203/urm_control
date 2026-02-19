#!/bin/bash
set -e

echo "============================================"
echo "  ROS Noetic Installation for U-Arm Project"
echo "============================================"
echo ""

# Step 1: Add ROS repository
echo "[1/6] Adding ROS repository..."
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros-latest.list'

# Step 2: Add ROS key
echo "[2/6] Adding ROS GPG key..."
sudo apt-get install -y curl > /dev/null 2>&1
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -

# Step 3: Update apt
echo "[3/6] Updating package lists..."
sudo apt-get update

# Step 4: Install ROS Noetic (desktop-full for complete setup)
echo "[4/6] Installing ROS Noetic (this will take several minutes)..."
sudo apt-get install -y ros-noetic-desktop-full

# Step 5: Setup environment
echo "[5/6] Setting up ROS environment..."
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
source /opt/ros/noetic/setup.bash

# Step 6: Install rosdep and other tools
echo "[6/6] Installing ROS build tools..."
sudo apt-get install -y python3-rosdep python3-rosinstall python3-rosinstall-generator python3-wstool build-essential python3-pip git
sudo rosdep init 2>/dev/null || true
rosdep update

echo ""
echo "============================================"
echo "  ROS Noetic installed successfully!"
echo "============================================"
echo ""

# Now clone and set up the U-Arm project
echo "[Extra] Setting up U-Arm project..."
cd ~
if [ ! -d "urm_control" ]; then
    git clone https://github.com/MINT-SJTU/LeRobot-Anything-U-Arm.git urm_control
else
    echo "urm_control directory already exists, skipping clone"
fi

cd ~/urm_control

# Install Python dependencies (non-ROS ones)
echo "Installing Python dependencies..."
pip3 install pyserial numpy feetech-servo-sdk

# Build the catkin workspace
echo "Building catkin workspace..."
source /opt/ros/noetic/setup.bash
catkin_make
echo "source ~/urm_control/devel/setup.bash" >> ~/.bashrc

echo ""
echo "============================================"
echo "  ALL DONE!"
echo "  ROS Noetic + U-Arm project ready."
echo "  Close and reopen Ubuntu terminal to use."
echo "============================================"
