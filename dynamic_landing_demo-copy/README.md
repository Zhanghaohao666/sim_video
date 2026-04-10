# Dynamic Landing Demo

This is a self-contained Gazebo Classic demo for a staged dynamic landing sequence:

- a dedicated moving platform follows a fast, smooth trajectory with continuously changing heading and speed
- an official PX4 Iris visual model uses a dynamic closed-loop controller instead of direct pose teleportation
- the quadrotor takes off, hovers briefly, accelerates to track the platform, and then lands smoothly on top

The quadrotor geometry comes from the official PX4 Gazebo Classic Iris model, and the controller is tuned around those parameters.

- Source geometry reference:
  `/mnt/A/hust_myc/_tmp_px4_sitl_gazebo_classic/PX4-SITL_gazebo-classic-main/models/iris`

## Files

- `worlds/dynamic_landing.world`: logistics yard scene, moving platform, quadrotor, and camera
- `models/moving_platform`: fast moving landing platform
- `models/px4_iris`: PX4 Iris visual and collision model adapted for this demo
- `src/*.cc`: Gazebo Classic model plugins

## Run

```bash
cd /mnt/A/hust_myc/sim_video/dynamic_landing_demo
./run_demo.sh
```

## Notes

- This demo stays in Gazebo Classic and does not depend on the PX4 flight stack or ROS, but the quadrotor no longer uses direct scripted pose tracking.
- The platform trajectory is smooth, fast, and bounded, with coupled translation and heading changes.
- The quadrotor uses a simplified multirotor dynamics model with aerodynamic damping, a staged takeoff-hover-track-descend controller, and rotor visual animation.
- After touchdown, the controller creates a fixed landing constraint so the vehicle rides with the platform without a visible snap-to-pose.
