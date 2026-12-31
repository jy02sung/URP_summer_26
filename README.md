# Dual-Arm Humanoid | Vision-Based Pick and Place

This ROS Noetic project uses ArUco markers to locate a box and coordinates both arms to grasp and move it in Gazebo. Pinocchio provides the robot kinematics and dynamics.

## Grasp and lift demo

[![Gazebo simulation of the humanoid lifting a box with both arms and lowering it back onto the stand](media/dual-arm-lift.gif)](media/dual-arm-lift.mp4)

[Watch the full 21-second recording (MP4)](media/dual-arm-lift.mp4)

The full recording shows the left and right grip forces alongside the target force in rqt. The panel above the robot displays both end-effector positions in world coordinates.

[Pick-and-place workflow](VISION_PICKPLACE_WORKFLOW.md) · [Run in Gazebo](RUN_GAZEBO.md)
