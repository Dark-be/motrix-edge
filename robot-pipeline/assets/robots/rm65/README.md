# Standard RM65 kinematics assets

Official source: https://github.com/RealManRobot/ros2_rm_robot
Pinned commit: `5f6c295d4f181c8428302e211e9cb53a4c3983bf`
Source path: `rm_description/urdf/rm_65.urdf`.
The original URDF and Apache-2.0 LICENSE are retained under [mjcf/arm](mjcf/arm/): the license beside the MJCF and the URDF under `resources/src/rm_description/urdf/`.

## Conversion

[rm65.xml](mjcf/arm/rm65.xml) is a kinematics-only MJCF derivative. Each URDF joint origin becomes
a nested body transform; URDF fixed-axis RPY is converted to MJCF wxyz quaternion.
Joint names, axes, mechanical limits, link masses, centers of mass and full inertia
tensors are retained. The fixed base is the world origin; the endpoint is Link6.
Visual/collision meshes and fixed-base inertia are omitted: this is not a collision
or dynamics simulation asset. No ROS runtime is needed.

This is the standard 144 mm wrist model, not the 6f/6fb variant. No chassis mounting
rotation or gripper offset is baked in; configure the actual tool through robot.tcp.
Runtime limits intersect the model bounds with existing hardware limits; configuration
may only narrow them. Joint-space interpolation does not promise Cartesian straight lines.

Validate conversion against the retained URDF FK, numerical Jacobian, and IK round trips.
Real hardware joint direction, zero position and flange pose require separate acceptance.
