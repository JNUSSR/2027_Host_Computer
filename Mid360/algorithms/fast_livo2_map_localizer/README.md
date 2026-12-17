# FAST-LIVO2 Map Localizer

Independent PCD map localization using ordinary FAST-LIVO2 local odometry and
sensor-timestamped world clouds. Corrections stay outside the LIVO2 estimator.

The node uses two-stage PCL GICP, residual and geometry checks, bounded
corrections, repeated initialization confirmation, loss detection and local
recovery. Manual initialization requires an approximate initial position and yaw.

Set `initialization_mode: global` to try stationary startup localization using
PCL FPFH and SampleConsensusPrerejective before GICP and fresh-frame confirmation.
See `config/global_localization.yaml`. This mode assumes the same floor and
mounting height, and does not add global recovery after the first TRACKING state.

YAML positions and distances use centimeter parameters ending in `_cm`.
The display and CSV position fields use centimeters with two decimal places.
PCD coordinates, ROS pose messages and internal calculations use meters.

See [the usage guide](../../docs/MAP_LOCALIZATION.md) for configuration,
commands, coordinate conventions, status topics, logs and limitations.
