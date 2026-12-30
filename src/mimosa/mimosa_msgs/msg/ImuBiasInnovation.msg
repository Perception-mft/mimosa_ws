# Change of the IMU bias estimate caused by one exteroceptive update (LiDAR or radar):
#   innovation = bias after the update - bias predicted before it
# The bias model is constant, so the predicted bias is the estimate at the previous graph state.
# No sensor measures the bias directly. The optimizer infers it from the pose innovation, so this is the
# applied correction, already weighted by the uncertainties, and not a raw measurement residual.
# header.stamp is the time of the corrected graph state. header.frame_id is the body frame that the
# biases are expressed in.
std_msgs/Header header

uint64 state_index  # graph state, as in FactorGraphState

geometry_msgs/Vector3 accelerometer  # [m/s^2]
geometry_msgs/Vector3 gyroscope      # [rad/s]
