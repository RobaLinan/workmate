#!/bin/bash
export DISPLAY=:0
export SDL_VIDEO_X11_XRANDR=0   # 自定义 mode + pygame 全屏必需，否则 BadRRCrtc 崩溃
pkill -f plank
pkill -f xfce4-panel
pkill -f xfdesktop
source ~/workmate_ws/install/setup.bash
ros2 launch workmate_bringup workmate.launch.py 
