# PX4 message synchronization

Date: 2026-07-28

## Synchronization target

`px4_msgs/msg` was synchronized with the effective message definitions in:

- `/home/parkjeongsu/PX4-Optimized/msg`
- `/home/parkjeongsu/PX4-Autopilot/msg`

`PX4-Optimized` and `PX4-Autopilot` contain the same PX4 message definitions.
For messages that have a definition in `msg/versioned`, the versioned definition
is the effective ROS 2 definition and was placed in `px4_msgs/msg`.

Verification result:

- Effective upstream PX4 messages checked: 234
- Content mismatches: 0
- Total LattePanda messages after synchronization: 283

## Preserved LattePanda custom messages

The following 11 messages are not supplied by the synchronized PX4 source and
were intentionally preserved:

- `GpsInjectData.msg`
- `MocapPose.msg`
- `NpfgStatus.msg`
- `RoverMecanumGuidanceStatus.msg`
- `RoverMecanumSetpoint.msg`
- `RoverMecanumStatus.msg`
- `RoverVelocityStatus.msg`
- `VehicleAngularAccelerationSetpoint.msg`
- `VehicleMocapOdometry.msg`
- `VehicleThrustNonNorm.msg`
- `VehicleTorqueNonNorm.msg`

## API compatibility and build verification

The synchronized definitions regenerate the current ROS 2 C/C++/Python message
API. Existing LattePanda code was compiled against that regenerated API. No
manual application-source API change was required because all current message
field accesses remain compatible.

Commands verified:

```bash
colcon build --packages-select px4_msgs --cmake-clean-cache \
  --event-handlers console_cohesion+

colcon build --packages-select px4_ros_com \
  --event-handlers console_cohesion+

colcon build --event-handlers console_cohesion+
```

Final full-workspace result:

```text
Summary: 12 packages finished [56.5s]
```

`px4_offboard` emitted only a setuptools warning about the legacy
`tests_require` option. It did not cause a build failure.

Optitrack/motion-capture integration was intentionally not changed in this
synchronization.
