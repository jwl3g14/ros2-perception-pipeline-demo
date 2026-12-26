# ROS 2 Perception Pipeline

A ROS 2 Humble pipeline that goes from camera images to grasp points. It detects and tracks objects on a shelf, estimates depth from the single camera, and works out where each object is, how big it is, and where a gripper should take it.

![Left: a simulated robot arm moves its wrist camera past a shelf of cans. Right: the pipeline's output on that camera, with a numbered box, size, distance and grasp point on each can.](docs/pipeline.gif)

*Left: the arm in Gazebo. Right: `/viz/overlay`, what the pipeline makes of the arm's camera. Numbers stay with the cans as the camera moves. Yellow marks a side grasp, magenta a grasp from the top for objects wider than the gripper. Detection is stock YOLOv8n, mistakes included: it briefly takes the lower shelf for a dining table.*

## Pipeline

```mermaid
flowchart LR
  cam["camera<br/>Gazebo, photo or webcam"] -->|"/camera/image_raw"| trk["tracker_node<br/>YOLOv8 + BoT-SORT"]
  cam -->|"/camera/image_raw"| dep["depth_node<br/>MiDaS"]
  trk -->|"/tracks"| est["object_estimator_node<br/>2D box + depth to 3D"]
  dep -->|"/depth/raw"| est
  est -->|"/objects"| grasp["grasp_node<br/>side or top grasp"]
  est -->|"/objects"| viz["viz_node<br/>overlay"]
  grasp -->|"/grasps"| viz
```

- **Tracking.** YOLOv8 finds the objects and BoT-SORT (or ByteTrack) gives each one an ID that lasts across frames.
- **Depth.** MiDaS estimates depth from one image. Its output is relative and *inverse*: larger means closer, with no units. The estimator inverts it and scales it with one known distance (`depth_scale`).
- **3D state.** The pixel box is projected through the camera intrinsics to a position in meters, and a width and height. `/objects` carries everything later stages need, so the grasp node never looks at the depth image, and a better estimator can replace this one without touching the rest.
- **Grasp.** From the side, at 40% of the height from the top, unless the object is wider than the gripper. Then from above.

## On a real shelf

![Left: the MiDaS depth map of a shop fridge. Right: the same photo with numbered boxes and grasp points on the bottles.](docs/shelf.jpg)

This is a phone photo of a shop fridge going through the same nodes (`source:=image`). Here the detector is `models/cold_drinks.pt`, a YOLOv8n I fine-tuned on drinks: 27 labels covering 12 brands in cans and bottles.

| Fine-tuning | |
|---|---|
| Base model | YOLOv8n, 20 epochs at 640 px |
| Validation mAP50 | 0.958 |
| Validation mAP50-95 | 0.883 |
| Validation precision / recall | 0.859 / 0.900 |

Those scores are on the dataset's own validation split. A real shelf is harder. In the photo above the model finds 11 of the 16 front bottles, but names only 4 of those 11 correctly. Six are from brands it never saw in training (F&N, A&W and Sting), so it gives them the closest name it knows. Fixing that takes photos from the actual store.

The geometry holds up better. With `depth_scale` set so that a typical 500 ml bottle is about 23 cm tall, the individual bottles come out 20 to 26 cm tall and 7 to 9 cm wide, at 0.70 to 0.94 m.

## Quick start

You need Linux and Docker. A GPU is optional.

```bash
git clone https://github.com/jwl3g14/ros2-perception-pipeline-demo.git
cd ros2-perception-pipeline-demo

xhost +local:docker          # let the container open windows
docker compose up -d --build
docker exec -it ros2-perception bash

# Inside the container
colcon build --base-paths src
source install/setup.bash
```

With an NVIDIA GPU and the Container Toolkit, start it with `docker compose -f docker-compose.yml -f docker-compose.gpu.yml up -d --build` instead. For a webcam, add `-f docker-compose.webcam.yml`.

**Simulated arm.** Run each command in its own terminal (`docker exec -it ros2-perception bash`):

```bash
ros2 launch robot_description simulation.launch.py world:=realistic
ros2 launch perception_pipeline perception.launch.py
ros2 run rqt_image_view rqt_image_view /viz/overlay
ros2 run perception_pipeline teleop_node    # move the arm
```

| Keys | Joint |
|---|---|
| `Q` / `W` | Rotate the base |
| `X` / `Z` | Tilt the arm |
| `S` / `A` | Bend the elbow |
| `1` / `2` | Rotate the wrist |
| `Space` / `Esc` | Back to the starting pose / quit |

**Photo of a shelf.** No simulator needed:

```bash
ros2 launch perception_pipeline perception.launch.py source:=image
ros2 run rqt_image_view rqt_image_view /viz/overlay
```

`data/test_images` has two more shelves to try with `image_path:=/ros_ws/data/test_images/shelf_tea.jpg`. They are harder: almost nothing on them is in the training data.

The first run downloads the YOLOv8n and MiDaS weights. On four CPU cores without a GPU, the pipeline produces about 5 results per second at 640x480, and fewer with Gazebo running on the same cores.

## Topics

| Topic | Type | Content |
|---|---|---|
| `/camera/image_raw` | `Image` | Camera |
| `/tracks` | `Detection2DArray` | Box, class, confidence and track ID |
| `/depth/raw` | `Image` (32FC1) | Relative inverse depth |
| `/objects` | `Detection3DArray` | Position, size, class, confidence and track ID |
| `/grasps` | `PoseArray` | Grasp position and approach direction |
| `/viz/overlay` | `Image` | Everything drawn on the camera image |
| `/viz/grid` | `Image` | Camera, depth and overlay side by side |

`/tracks`, `/depth`, `/objects` and `/grasps` each have an `/image` topic showing that stage alone.

## Settings

`perception.launch.py` picks sensible values for each image source. Override any of them on the command line:

| Argument | Meaning |
|---|---|
| `source` | `gazebo` (default), `image` or `webcam` |
| `model_path`, `confidence` | Detector weights and score threshold |
| `fx`, `fy`, `cx`, `cy` | Camera intrinsics |
| `depth_scale` | Distance in meters to the closest point in view |
| `image_path` | Photo for `source:=image` |

Nodes can also run on their own with `ros2 run perception_pipeline <node>`. For example, `ros2 run perception_pipeline tracker_node --ros-args -p tracker:=bytetrack` switches the tracker, `inverse_depth:=false` lets `object_estimator_node` take metric depth from an RGB-D camera, and `gripper_max_width` sets the gripper for `grasp_node`.

## Limitations

- **Distances and sizes are approximate.** MiDaS knows which things are closer, not how far away they are, and `depth_scale` only holds while the closest point stays put. In simulation, at the arm's starting pose, the cans come out at about 0.75 m and 13 x 28 cm. The truth is 0.70 m and 11 x 23 cm. An RGB-D camera would fix this.
- **Orientation is not estimated.** Objects are assumed to stand upright.
- **Grasps are a rule based on object width**, and nothing executes them. The arm moves by keyboard only.
- **Intrinsics are settings**, not read from `/camera/camera_info`.

[docs/production-notes.md](docs/production-notes.md) covers what a system for real stores would need beyond this.

## Layout

```
docker/                  image: ROS 2 Humble, Gazebo Classic, PyTorch
data/test_images/        photos of shop shelves
models/cold_drinks.pt    YOLOv8n fine-tuned on drinks
src/perception_pipeline/ the pipeline: one folder per node, launch file, tests
src/robot_description/   4-joint arm with a wrist camera, shelf worlds, ros2_control setup
```

Run the tests with `colcon test --base-paths src --packages-select perception_pipeline` and see the results with `colcon test-result --verbose`.

## License

Copyright 2026 Jin Wei Lim. The code is licensed under [Apache-2.0](LICENSE).

The tracker and detector nodes use [Ultralytics](https://github.com/ultralytics/ultralytics), and `models/cold_drinks.pt` is fine-tuned from its YOLOv8n. Both are AGPL-3.0, which applies if you distribute or host the pipeline with them. [MiDaS](https://github.com/isl-org/MiDaS) (MIT) and the [Gazebo models](https://github.com/osrf/gazebo_models) (CC BY 3.0) are downloaded, not included.
