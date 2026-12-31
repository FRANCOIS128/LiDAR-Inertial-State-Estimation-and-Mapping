# LiDAR-Inertial State Estimation and Mapping

Our team built a C++17 program that estimates a sensor’s path through a simulated room and combines its laser scans into a 3D map. The simulator gives us a reference trajectory, so we can check the position estimate at every scan.

**[View trajectory](results/trajectory.png)** · [View map](results/map.png) · [View Code](src/main.cpp) · [Build and run](#build-and-run)

## What we implemented

We filter and downsample each point cloud, then use point-to-point iterative closest point (ICP) to align consecutive scans. Inertial measurements predict motion between scans. An error-state extended Kalman filter (EKF) combines these predictions with the LiDAR pose estimates.

## Architecture

```mermaid
flowchart LR
    L[LiDAR] --> F[range filter + voxel]
    F --> ICP[point-to-point ICP]
    ICP --> LO[lidar odometry]
    IMU[IMU] --> PROP[IMU propagation]
    LO --> EKF
    PROP --> EKF[EKF]
    EKF --> T[trajectory]
    EKF --> M[map]
```

The [odometry module](src/odometry/lidar_odometry.cpp) chains the relative transforms. The [mapper](src/mapping/mapper.cpp) uses the fused poses to place points in a shared voxel map.

## Method

### Scan alignment

A rigid transform maps a source point into the target frame. ICP uses a KD-tree to find nearest neighbours and singular value decomposition to solve for the rotation and translation.

```text
p' = R p + t
T* = argmin_T  sum_i || T p_i - q_i ||^2
```

### Inertial prediction

The [IMU propagator](src/imu/imu_propagator.cpp) corrects for gyroscope and accelerometer biases. It uses the current orientation to express acceleration in the world frame.

```text
a = R * (acc - ba) + g
R_next = R * Exp((w - bg) * dt)
p_next = p + v * dt + 0.5 * a * dt^2
v_next = v + a * dt
```

### Fusion

The [EKF](src/estimation/ekf.cpp) tracks a 15-dimensional error state covering position, velocity, orientation and the two sensor biases. At each LiDAR update, the filter computes the position and rotation residuals, then injects the correction into the navigation state.

```text
P_pred = F P F^T + Q
K = P_pred H^T (H P_pred H^T + R_meas)^(-1)
dx = K * residual
```

## Result

On a single eight-second synthetic sequence, the system processed 81 LiDAR scans and 801 IMU samples. We initialised the first pose from the reference trajectory. The root mean square position error across the 81 poses was **1.41 cm** in the same world frame.

[Error metrics](results/metrics.csv) · [Run statistics](results/runtime.csv) · [Position error over time](results/position_error.png)

![Estimated trajectory compared with the simulated path](results/trajectory.png)

![Point cloud map of the simulated room](results/map.png)

## Limitations

- The simplified error-state model omits some coupling terms.
- Consecutive scan matching can accumulate drift. The system has no loop closure.
- The reported result covers a single simulation. Accuracy with physical sensors remains untested here.

## Build and run

Use a C++17 compiler, CMake 3.16 or later, Eigen3 and PCL. The plotting and evaluation scripts also require Python 3.

```bash
cmake -S . -B build
cmake --build build -j
./build/lio_demo --output output
```

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python scripts/plot_trajectory.py
python scripts/evaluate_trajectory.py
```

```bash
cd build && ctest
```

## Files

| Path | Contents |
|---|---|
| `include/` | C++ headers |
| `src/` | Estimation, registration, mapping and simulation |
| `tests/` | Unit tests |
| `scripts/` | Trajectory plots and error calculations |
| `data/sample/` | Example inputs |

An IMU row contains `timestamp,ax,ay,az,gx,gy,gz`. A reference trajectory row contains `timestamp,x,y,z,qx,qy,qz,qw`. Each LiDAR scan has its own PCD file.
