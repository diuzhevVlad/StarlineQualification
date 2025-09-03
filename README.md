# StarlineQualification

## Setup
Setup the repository:
```
git submodule init && git submodule update
```

For Docker usage we provide scripts:
```
./docker/build.sh
./docker/run.sh
```

**Data (rosbags) should be stored in *data* folder (repo root will be mounted to /ws inside the container). E.i. data/tb_office_v02**

After running docker container, build packages with:

```
colcon build
```

For fine visualization, please copy provided rviz config to kiss-icp folder:
```
cp conf/kiss_icp.rviz install/kiss_icp/share/kiss_icp/rviz/kiss_icp.rviz 
```

## Launching the solution
You can run the whole solution with master script (assuming **tb_office_v02** rosbag is in **data** folder):
```
./run_all.sh
```

Or you can manually launch all the scripts:
```
ros2 launch kiss_icp odometry.launch.py config_file:=conf/config.yaml topic:=/livox/lidar 
```
```
python3 src/cross_detector.py
```
```
python3 src/2dmap.py
```
```
ros2 bag play data/tb_office_v02
```