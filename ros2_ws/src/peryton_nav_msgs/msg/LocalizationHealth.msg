# Health of SLAM/VIO localization, published by peryton_nav/health_monitor.
uint8 GOOD=0
uint8 DEGRADED=1
uint8 LOST=2

builtin_interfaces/Time stamp
uint8 state
string reason              # human-readable, shown in the GCS
float32 position_std_m     # NaN if unknown
int32 tracked_features     # -1 if the VIO doesn't report it
float32 odom_rate_hz
float32 odom_age_s
