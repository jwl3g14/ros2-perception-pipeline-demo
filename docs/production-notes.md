# Taking it to production

This repository covers the perception loop. A robot that restocks real shelves needs more around it. These notes sketch how the pieces would fit together, and which of them exist here.

| Stage | What happens | In this repository |
|---|---|---|
| **Training** (offline) | Collect and label images, fine-tune the detector, validate on a held-out set, export the weights | The fine-tuned weights; training was done separately |
| **Deployment** (per store) | Install the robot, calibrate the camera and the robot-to-camera transform, map which product goes where, load or fine-tune the model, test | Simulation only, no real calibration |
| **Operation** (live loop) | Perceive, decide, act, recover | Perceive |
| **Improvement** (ongoing) | Review failures, retrain, roll out updates | Not started |

## Training data

| Source | How | Labels |
|---|---|---|
| Simulation (Gazebo, Isaac Sim) | Render with randomized lighting, placement and camera | Automatic |
| Store photos | Provided by the shop | By hand (Roboflow, CVAT) |
| Product CAD models | Provided by the manufacturer | Exact 3D shape |
| On-robot images | Captured while operating | By hand |

## The live loop

1. **Perceive.** Camera to detection, tracking, 3D state and grasp points. This is what the nodes in this repository do.
2. **Decide.** Compare the shelf with the plan: a missing product needs restocking, a misplaced one needs moving, a fallen one needs picking up, a full shelf needs nothing.
3. **Act.** Plan the motion, execute the grasp, check that it worked, update the shelf state. MoveIt 2 is the natural fit for planning.
4. **Recover.** If a grasp fails, retry with an adjusted pose, try another grasp point, then ask a teleoperator. If an object is unknown, log it for training and ask a person to identify it.

## Continuous improvement

Low-confidence detections go to a person for review. Reviewed cases and failures become training data for the next version. A new product follows the same path: the store sends photos or CAD, the data is added, the model is fine-tuned, and the robots update over the air.

## Component choices

| Component | This project | Production |
|---|---|---|
| Depth | MiDaS, relative depth from one camera | RGB-D camera, metric depth |
| Object pose | Box and depth, assumed upright | FoundationPose, PoseCNN or DenseFusion |
| Tracking | BoT-SORT | The same, or transformer-based |
| Grasp | Rule based on object width | Contact-GraspNet or Dex-Net |
| Motion | Keyboard teleoperation | MoveIt 2 with collision avoidance |
| Failure recovery | None | Retry, then teleoperation |
| Several stores | Not applicable | One model, calibrated per store |
