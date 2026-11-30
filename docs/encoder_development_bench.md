# Read-only encoder development bench

This bench reads one SPARK MAX primary encoder through the local REV Hardware
Client 2 telemetry service and publishes `/joint_states` as `motor_test_0`.
It is separate from the mock drivetrain, does not start drive controllers, and
sends no motor output, configuration, or enable commands. The REV client must
remain open and connected; its own service manages the USB controller. The
client's internal telemetry API is undocumented and was observed with version
1.5.0; other client versions may differ. This is a development-host interface,
not the final Jetson transport or a physical safety system.

Start REV Hardware Client 2 and connect the SPARK MAX, then in a sourced and
built workspace run:

```bash
ros2 launch lb_launch bringup.launch.py bench:=development
```

In another sourced terminal:

```bash
ros2 topic echo /joint_states
```

The default controller CAN ID is `1` and local client port is `52714`; override
with `motor_device_id:=N` or `rev_client_port:=PORT` as needed. Exactly one
matching SPARK MAX must be present. The default `bench:=mock` preserves existing
mock behavior. Development mode suppresses both the mock drivetrain and webcam
profile. A full-robot bench is not implemented.

The published position is motor-shaft relative angle in radians, velocity is
radians/second, and effort is empty. The client reports rotations and RPM; the
bench assumes the controller's primary encoder position and velocity conversion
factors are at their default 1.0. Verify those factors before treating the values
as calibrated. These are motor readings, not wheel readings: no gear ratio or
wheel dimensions are assumed. The timestamp is when ROS receives the sample,
not the controller's measurement time. A reader continuously drains the REV
stream and the publisher uses the newest sample at up to 20 Hz; intermediate
samples are discarded. On connection failure or timeout the node stops
publishing and retries; the REV client's own telemetry may internally cache
values, so this bench is not a safety or freshness authority.

The client was observed publishing primary encoder position and velocity on
2026-11-30 with SPARK MAX firmware 26.1.5. Runtime control, emergency stops,
calibration and four-wheel mapping remain unvalidated.
