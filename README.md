# Simplified Attitude and Orbit Simulator

MATLAB/Simulink 6DOF simulation of a 1U CubeSat ADCS. Models the full loop from orbit propagation through sensors, estimation, control, and actuation.

Default scenario: 500 km sun-synchronous orbit, ground target at São Paulo.

## What's in it

- **Orbit:** Two-body gravity + J2 perturbation
- **Attitude dynamics:** Rigid body dynamics and quaternion kinematics. Perturbation torques: gravity gradient, aerodynamic drag, solar radiation pressure, residual magnetic dipole
- **Environment:** IGRF-14, NRLMSISE-00, IAU-76 frame conversions, cylindrical eclipse, solar ephemeris
- **Sensors:** Gyro (ADXRS453), magnetometer (PNI RM3100), sun sensor (NSS AQUILA-D02), star tracker (arcsec Sagitta) — all parameterized from datasheets
- **Estimation:** MEKF (uses gyro, mag, sun sensor and star tracker), TRIAD
- **Trajectory generation:** Inertial, nadir, sun pointing, ground target tracking
- **Control:** Quaternion-feedback PD, B-dot detumbling
- **Actuators:** Reaction wheels (DC motor model, Portescap 20ECF14, PI speed loop) / magnetorquers (NSS NCTR-M003)
- **Visualization:** VTS export script (courtesy of Claude)

## Requirements

MATLAB R2025a+, Simulink, Aerospace Toolbox

## Usage

```matlab
run main.m
```

## Structure

```
soad/
├── main.m                 Entry point
├── export_vts.m           CIC OEM/AEM export for VTS
├── model.slx              Simulink model
├── config/
│   ├── load_constants.m   Physical constants (WGS-84, EGM96)
│   ├── load_scenario.m    Epoch, orbit elements, ground target
│   ├── load_hardware.m    Satellite body, sensors, actuators
│   ├── load_fsw.m         Controller gains, MEKF config, sim settings
│   └── load_ic.m          Initial conditions from scenario
├── fsw/
│   ├── mekf.m             Multiplicative Extended Kalman Filter
│   ├── triad.m            TRIAD determination
│   ├── nadir_pointing.m   Nadir pointing
│   ├── target_tracking.m  Ground target tracking
│   └── sun_pointing.m     Sun pointing
└── utils/
    ├── quat_mul.m, quat_err.m, quat2dcm.m, dcm2quat.m, skew_mat.m
    ├── R1.m, R3.m
    ├── koe2eci.m, ecef2eci.m
    └── greg2jd.m, gmst.m
```
## Examples (VTS Visualization)

1. Ground Target Tracking

https://github.com/user-attachments/assets/17e2450d-faf1-47ba-bc4c-3cb7422f293d

2. Nadir Pointing

https://github.com/user-attachments/assets/ab5ae276-bb23-49c4-9e57-d8ea0db3ccd7

3. Sun Pointing

https://github.com/user-attachments/assets/fbc9a979-26e9-4426-9b4b-0f0f46871f7b

## To-do

- Fix target tracking trajectory geenration

## Notes

Work in progress. Personal/academic project.
