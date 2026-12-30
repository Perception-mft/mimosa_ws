# Integrated IMU data alone, from the last graph state (k-1) to the current scan (k). The measurements
# are bias corrected. The start pose, start velocity and gravity are NOT included, so position is not
# the distance travelled, and a stationary IMU still gives a velocity and position change (gravity reaction).
# With R, p, v, g (gravity vector) in the map frame, the predicted state is:
#   R_k = R * Exp(rotation)
#   v_k = v + g * delta_t + R * velocity
#   p_k = p + v * delta_t + 0.5 * g * delta_t^2 + R * position
# header.stamp is the time of the current scan. The deltas are expressed in the body frame at k-1.
std_msgs/Header header

float64 delta_t                  # integration time [s]
geometry_msgs/Vector3 rotation   # rotation vector, integral of the angular velocity [rad]
geometry_msgs/Vector3 velocity   # integral of the specific force [m/s]
geometry_msgs/Vector3 position   # double integral of the specific force [m]
