#!/bin/bash
export DISPLAY=:0
pkill -f plank
pkill -f xfce4-panel
pkill -f xfdesktop
source ~/workmate_ws/install/setup.bash
ros2 launch workmate_bringup workmate.launch.py 
