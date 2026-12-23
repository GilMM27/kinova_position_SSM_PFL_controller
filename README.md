# Kinova position SSM+PFL controller

The Kinova position controller drives the Kinova Gen3 tool to a GUI position target. For live tracking it obtains separation measurements from the mc_rtc SSM+PFL constraint. Set `SSMPFL.HumanRobot` to the tracked robot name. Without a configured human robot, the controller runs the position task with no human SSM+PFL rows. When a human robot is configured but tracking status is unavailable, the controller holds its last command.

## Source layout

`src/KinovaPositionSSMPFLController.cpp` implements the controller in a shared library. `src/api.h` exports its class symbols, and `src/lib.cpp` registers the loadable mc_rtc controller. `src/CMakeLists.txt` builds and installs both targets. The SSM+PFL row math and solver registration live in mc_rtc's `mc_tvm` and `mc_solver` libraries.

## Build with the superbuild

The superbuild registers this repository in `extensions/kinova_position_SSM_PFL_controller.cmake` and builds `mc_mujoco` first when SMPL-H logging is enabled, so its public contact snapshot header is available to the controller.

Enable Kinova support and SMPL-H playback in the superbuild, then run `mc_build`. Standalone builds can leave `WITH_SMPLH_CONTACT_LOGGING=OFF` to omit the simulator header dependency. The controller still expects the Kinova robot, its `tool_frame`, and the monitored joint and region names.

`SMPLH_selected_point_observer_force_N` projects estimated external joint torques onto the normal of the selected distance witness, independently of simulated contacts. The observer plugin must be installed for the configured pipeline to load. With contact logging enabled, `SMPLH_selected_point_torque_force_N` and `SMPLH_selected_point_mujoco_force_N` provide the existing MuJoCo pointwise proxy comparison for the selected closest region/link. The configured observer uses measured joint torque and encoder velocity, with feedback disabled. Use `SMPLH_selected_point_force_valid` to identify comparable samples; `SMPLH_selected_point_force_difference_N` remains the signed difference between the two MuJoCo values. `SMPLH_selected_point_ForceMaxN` follows that region's configured limit. Regional `ForceMaxN` and exceedance use the solved MuJoCo force sum (`SMPLH_<region>_positive_normal_sum_N`). These simulation estimates are not physical force-limit measurements.

For a combined `mc_log_ui` plot, put the selected point force series and `SMPLH_selected_point_ForceMaxN` on the left axis (N), and `SSMPFL_closest_relative_speed_mps` with `SSMPFL_closest_relative_speed_limit_mps` on the right axis (m/s). The speed pair is the geometrically closest region/link at each tick. Positive relative speed means the robot and human are approaching along that pair's normal; the logged limit subtracts the same human velocity term from the QP's robot speed budget. Invalid distance samples appear as gaps. The saved plot in `examples/mc_log_ui_force_speed.json` uses this layout; add its entry to `~/.config/mc_log_ui/custom_plot.json` to open it from **User plots**.

The smoke test requires the Kinova robot module and is disabled by default. Configure with `-DBUILD_TESTING=ON` to run it; the shared API package must be installed before configuring.

## Run

Set `MainRobot: Kinova`, `Enabled: KinovaPositionSSMPFLController`, and `Timestep: 0.001` in `mc_rtc.yaml`. Copy `examples/ssm_pfl_example.yaml` to `~/.config/mc_rtc/controllers/KinovaPositionSSMPFLController.yaml` and set the 14 `Regions` values and the monitored `Links` list under the `constraints:` entry with `type: ssmPfl`. In an existing override, replace `capacity` with the seven-joint `Links` list from the example. The constraint creates one fixed QP row per region/link pair, so the row count is inferred and no `capacity` setting is used. Speed rows are hard constraints. Keep `SSMPFL.MaxSampleAgeSeconds` and `SSMPFL.MaxModelWitnessErrorM` in the controller's input configuration. The controller uses sampled human velocity for both moving and held playback. Held playback supplies a valid zero velocity. Invalid measurements pause command updates; the requested GUI target remains and is retried when valid measurements return. A failed hard QP likewise leaves the last command in place and is retried on the next tick.

Set `MassFormulation: directional` (the default) or `MassFormulation: crb` in the `type: ssmPfl` constraint entry. The directional model uses the point Jacobian and joint-space inertia. The CRB model uses the total robot mass and its composite inertia about the center of mass, evaluated at each contact witness following Equation (17) in Wang, Dehio and Kheddar, *On Inverse Inertia Matrix and Contact-Force Model for Robotic Manipulators at Normal Impacts* (2021). Both models compute inverse effective mass along the contact normal for the PFL speed budget. Restart the controller after changing the setting.

`PositionTask.Weight` and `PositionTask.Stiffness` control the tool task. `PostureTask.Weight` and `PostureTask.Stiffness` control the weak posture preference. In `mc_rtc_gui`, move **Tasks → KinovaToolPosition → pos_target** to set the world-frame XYZ target.

Set `SSMPFL.SeparationGeometry` to `collision` (the default) to measure separation from the 14 SMPL-H contact capsules sized by `SMPLHContactSizes`, or `mesh` to use the SMPL-H surface mesh. Kinova geometry selection remains controlled by `SMPLH_ROBOT_GROUP`. Restart mc_mujoco after changing the setting.

The example's force and stiffness values are unverified simulation values, not calibrated safety limits.
