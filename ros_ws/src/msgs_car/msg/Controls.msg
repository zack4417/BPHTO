# BPHTO command for the first step after the measured state.
# Speed (m/s), yaw rate (rad/s) and longitudinal and lateral jerk (m/s^3).
float64 v
float64 w
float64 jx
float64 jy

# Candidate paths in goal order. Each contiguous block of batch.poses
# contains one full horizon of (x, y) positions in metres.
geometry_msgs/PoseArray batch
# Zero-based index of the selected path and total number of candidates.
int64 index
int64 goals
