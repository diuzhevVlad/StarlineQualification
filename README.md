# StarlineQualification

Setup:
```
git submodule init && git submodule update
```

```
./docker/build.sh
./docker/run.sh
```

In docker:
```
ros2 launch kiss_icp odometry.launch.py config_file:=conf/config.yaml topic:=/livox/lidar 
```
config for rviz in *conf* dir

```
python3 src/cross_detector.py
```

```
ros2 bag play data/tb_office_v02
```