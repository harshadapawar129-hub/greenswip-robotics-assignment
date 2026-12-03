# GreenSwip Robotics Assignment

A ROS 2 Jazzy-based robotics assignment focused on localization, sensor fusion, vision-based robot control, and autonomous navigation.

## Project Overview

This project explores different stages of a mobile robot autonomy pipeline, including:

- **Module A – EKF Localization:** Debugging and configuring sensor fusion using `robot_localization`.
- **Module B – Vision-Based Control:** Developing a vision-guided controller with manual override and watchdog safety.
- **Module C – Navigation:** Working with Nav2 task execution and navigation parameter configuration.

## Modules and Debugging

### Module A – EKF Localization and Sensor Fusion

**Objective:** Debug the Extended Kalman Filter (EKF) configuration and improve robot localization.

**Implementation:**
- Inspected the original EKF configuration.
- Reviewed sensor frequency, timeout, frame configuration, and TF relationships.
- Updated the EKF parameters in `ekf_fixed.yaml`.
- Verified localization output and transform availability.

**Debugging and Verification:**
- Compared localization output before and after configuration changes.
- Examined EKF logs and sensor frequency.
- Checked pose estimates and TF errors.
- Stored before-and-after evidence for comparison.

**Key files:** `ekf_buggy.yaml`, `ekf_fixed.yaml`, `localization.launch.py`, `localization.rviz`

### Module B – Vision-Based Robot Control

**Objective:** Implement a vision-based controller for steering a mobile robot using camera input.

**Implementation:**
- Processed video frames to estimate the target's position.
- Calculated normalized center error.
- Implemented proportional steering with a deadband.
- Limited angular velocity and adjusted linear speed during turns.
- Added manual override through `/manual_override`.
- Implemented a watchdog to stop the robot when camera input is lost.

**Debugging and Verification:**
- Tested steering response using sample video input.
- Verified manual override by checking that velocity commands became zero.
- Confirmed autonomous control resumed after manual override was released.
- Tested watchdog behaviour when video input stopped.
- Reduced the watchdog timeout and timer interval to meet the 0.5-second stop requirement.

**Key files:** `vision_control.py`, `Vision_control_starter.py`, `sample_path.mp4`, `module_b_override_evidence.txt`, `module_b_watchdog_evidence.txt`

### Module C – Nav2 Integration

**Objective:** Develop a navigation task using Nav2 and configure the required navigation parameters.

**Current work:**
- Nav2 task implementation in `nav2_commander_task.py`.
- Navigation parameter configuration in `nav2_params_snippet.yaml`.

**Debugging and Verification:**
- Navigation server availability and lifecycle state.
- Required action server and topic availability.
- Navigation parameter validation.
- Goal execution and result verification.

*Implementation and verification status: to be updated.*

## Repository Structure

```text
greenswip_assignment/
├── ekf_buggy.yaml
├── ekf_fixed.yaml
├── localization.launch.py
├── localization.rviz
├── mock_sensors.py
├── vision_control.py
├── Vision_control_starter.py
├── nav2_commander_task.py
├── nav2_params_snippet.yaml
├── sample_path.mp4
├── frame_0.png
├── frame_225.png
├── frame_440.png
├── frames_before.pdf
├── frames_after.pdf
├── before_pose.txt
├── before_tf_error.txt
├── after_pose.txt
├── after_tf.txt
├── after_hz.txt
├── after_ekf_log.txt
├── cmd_vel_test.txt
├── module_b_override_evidence.txt
├── module_b_watchdog_evidence.txt
└── .gitignore
```

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3
- `robot_localization`
- OpenCV (for vision processing)
- Nav2 (for navigation integration)

## Approach

Each module follows a systematic development process:

1. Understand the expected functionality.
2. Inspect the existing implementation and configuration.
3. Identify errors through logs, topics, parameters, and runtime behaviour.
4. Apply targeted corrections.
5. Test the corrected implementation.
6. Capture evidence and compare results.

The focus is on practical debugging, reliable robot behaviour, and verification rather than implementation alone.
