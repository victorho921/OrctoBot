# object_finder

Finds objects in the Gemini 335 color image, measures their distance with the depth
image, and places them on the map. It runs on the Raspberry Pi 4. It does not drive the
robot.

## Install (on the Pi)

Copy this folder to `~/Desktop/Ros2_ws/src/object_finder`, then:

```bash
sudo apt install ros-humble-vision-msgs ros-humble-cv-bridge ros-humble-tf2-geometry-msgs python3-opencv
cd ~/Desktop/Ros2_ws
colcon build --symlink-install --packages-select object_finder
source install/setup.bash
```

## Run

Start bringup and localization (Nav2 with a map, or slam_toolbox) as usual. Then, in two
terminals on the Pi:

```bash
ros2 launch robot_bringup camera.launch.py depth_registration:=true
ros2 launch object_finder object_finder.launch.py
```

`depth_registration:=true` is required: it lines the depth image up with the color image.

This looks for shoes. For 80 everyday objects instead, add `model:=coco`, and
`targets:="chair,bottle"` to limit it to some of them (names are in
`object_finder/detector.py`). Without a map, use `map_frame:=odom`.

Detection uses `input_size:=320` by default. `input_size:=416` finds shoes that look
smaller in the image but takes about twice as long. If Nav2 gets slow, lower `rate`: it
sets the pause between detections, so `rate:=0.5` waits two seconds. Sightings within 0.5 m of each other count as one object, so a
pair of shoes shows as a single marker.

## See it (in RViz on the WSL2 computer)

Set Fixed Frame to `map`, then add:

- MarkerArray on `/object_finder/markers`: a dot and a name for each object
- Image on `/object_finder/image/compressed`: the picture with boxes and distances

| Topic or service | What it is |
| :--- | :--- |
| `/object_finder/objects` | `vision_msgs/Detection3DArray`, objects seen at least 3 times |
| `/object_finder/clear` | `std_srvs/Trigger`, forgets every object |

An object that is moved stays at its old place on the map until you call `clear`.

## Models

- `shoe`: [YOLOv8s](https://docs.ultralytics.com/datasets/detect/open-images-v7/) trained
  on Open Images V7, cut down to its footwear classes. Licensed AGPL-3.0, which matters
  if you distribute the robot's software.
- `coco`: [YOLOX-nano](https://github.com/Megvii-BaseDetection/YOLOX), Apache 2.0.
