# Cyclo VR IK: inactive collision-row elimination

`cyclo_vr_active_collision_rows.patch` applies from the root of the ROBOTIS
`cyclo_control` source tree. It changes only the VR controller. All geometry
pairs are still distance-checked on every cycle. Geometry and collision margins
are unchanged.

The original controller gives a pair outside `collision_buffer` an unbounded
inequality and an independent nonnegative slack with positive linear cost. Its
optimal slack is zero, so eliminating that row/slack preserves the optimization
problem for joint velocity. Pairs at or inside the buffer retain their original
gradient, lower bound and slack penalty. Nonfinite distances/active gradients
fail the solve. Problem size is rebuilt when the number of relevant rows changes;
tracking weights and damping are retained.

The 2026-11-30 recorded 67-joint model has 2,632 collision pairs. In the tested
neighborhood, 16 fall inside the buffer: QP variables decrease from 2,834 to 218.
The tests cover eight nearby configurations with three solves each, plus a
synthetic moving-goal ROS loop. They do not replace a physical teleoperation test
or establish performance for every possible posture.

Build **both** packages together: this patch changes the VR controller class
layout, so replacing only the shared library is unsafe.

```bash
cd /path/to/cyclo_control
patch -p1 --dry-run < /path/to/cyclo_vr_active_collision_rows.patch
patch -p1 < /path/to/cyclo_vr_active_collision_rows.patch
colcon build --packages-select cyclo_motion_controller_core cyclo_motion_controller_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

On the current robot, the verified build was made separately in
`ai_worker:/tmp/vr-frequency-candidate`. The matching core library, VR executable
and source/header were installed while no process was using the core library.
The previous files and their target paths are recorded in
`/workspace/contactgrove_sharpa/backups/vr-frequency-1795172867669269744/manifest.json`.
Stop all core-library consumers before restoring those matching files together.

Evidence is in `artifacts/benchmarks/20261130-vr-frequency/`. For another rate
measurement, run `scripts/benchmark_vr_frequency.py` in the robot container with
the same URDF/SRDF and a finite 67-joint snapshot. It forbids domain 0 and uses
`/frequency_bench/*` topics in an isolated domain; it never launches hardware.
`scripts/qp_benchmark/` builds a non-ROS mathematical comparison harness. Its
`strict` option re-solves the assembled problem with tighter tolerances for the
comparison only; production solver tolerances are unchanged.
