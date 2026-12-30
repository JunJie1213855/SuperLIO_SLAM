# One sample per ESKF increment computation, after assembling the measurement.
# The header stamp is the scan end time; frame_id is the frontend world frame.
std_msgs/Header header
# Monotonic within this frontend instance, starting at 1. Empty scans may leave gaps.
uint64 scan_id
# One-based iteration within this scan; early convergence reduces the sample count.
uint32 iteration
# Number of downsampled scan points supplied to Observe().
uint64 input_points
# Number of valid point-to-plane observations in this iteration. The regular path
# accumulates these residuals into H^T V^-1 H and H^T V^-1 r. The experimental
# DALIO path reports its associated plane rows before direction projection.
# This excludes the IMU prior, rejected points and merely successful KNN queries.
uint64 observation_count
# Smallest eigenvalue of the unweighted 6x6 pose information matrix H^T H at this
# iteration. The experimental DALIO path fills this value. The regular Observe()
# path publishes NaN because it does not run the eigenvalue-based check.
float64 min_eigenvalue
