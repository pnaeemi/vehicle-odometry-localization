# Vehicle Localization Using Wheel-Based Odometry and GPS

## Project Overview

MATLAB-based vehicle localization using real-world CAN bus and GPS measurements from a MAN heavy-duty truck.

Developed as part of the Localization and Mapping course during my MSc in Autonomous Vehicle Control Engineering at Budapest University of Technology and Economics (BME).

## Objectives

- Reconstruct vehicle trajectories using wheel-based odometry.
- Synchronize CAN bus and GPS measurements.
- Perform coordinate transformations and heading alignment.
- Evaluate localization accuracy and accumulated position errors.

## Methodology

1. CAN bus data processing
2. Left and right wheel speed reconstruction
3. Vehicle kinematic modeling
4. Two-dimensional trajectory estimation
5. Temporal synchronization using linear interpolation
6. Coordinate translation and rotation
7. Position error and RMSE analysis


## Results and Visualization

### Wheel Speed Measurements

![Wheel Speeds](Left%20%26%20Right%20Wheel%20Speeds.png)

### Trajectory Before Alignment

![Before Alignment](Comparison%20Before%20Rotation.png)

### Trajectory After Alignment

![After Alignment](Comparison%20After%20Rotation.png)

### Position Error Over Time

![Position Error](Position%20Error%20over%20Time.png)

## Performance Evaluation

| Metric | Result |
|---|---:|
| Matched GPS samples | 549 |
| Mean position error | 1814.2 m |
| Maximum position error | 3849.2 m |
| Final position error | 3832.9 m |
| RMSE | 2215.6 m |

## Limitations and Future Improvements

The estimated trajectory exhibits substantial accumulated position errors. Further investigation is required to identify their underlying causes.

Potential improvements include:

- Wheel speed and vehicle parameter calibration
- Improved heading estimation
- IMU integration
- GNSS and odometry sensor fusion
- Extended Kalman Filter (EKF)

## Tools and Technologies

- MATLAB
- CAN Bus
- GNSS/GPS
- Vehicle Kinematics
- Wheel-Based Odometry

## Running the Code

The MATLAB implementation is available in `src/truck_odometry.m`.

The original measurement files, `ebc2.mat` and `gps2.mat`, are required to execute the script. These datasets are not included in this repository.

## Author

Parsa Naeimi

MSc Autonomous Vehicle Control Engineering

Budapest University of Technology and Economics (BME), Hungary

2026
