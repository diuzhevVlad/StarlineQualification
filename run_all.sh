#!/bin/bash

tmux new-session -d -s starline

tmux send-keys "ros2 launch kiss_icp odometry.launch.py config_file:=conf/config.yaml topic:=/livox/lidar" C-m

tmux split-window -h
tmux send-keys "python3 src/cross_detector.py" C-m

tmux split-window -v -t 0
tmux send-keys "python3 src/2dmap.py" C-m

tmux split-window -v -t 1
tmux send-keys "ros2 bag play data/tb_office_v02" C-m

tmux select-layout tiled
tmux attach -t starline
