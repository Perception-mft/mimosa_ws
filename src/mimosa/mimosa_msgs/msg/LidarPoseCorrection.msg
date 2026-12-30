# Body pose correction requested by the scan-to-map LiDAR residuals alone, before the IMU and the
# other factors are considered. It is one Gauss-Newton step from the predicted pose:
#   delta = -H^-1 * J^T * e
#   T_W_B_corrected = T_W_B_predicted * Exp([rotation, translation])
# header.frame_id is the body frame that the correction is expressed in.
std_msgs/Header header

# False if H is singular or there are no correspondences. The fields below are then zero.
bool valid
int32 n_correspondances

geometry_msgs/Vector3 rotation     # rotation vector [rad]
geometry_msgs/Vector3 translation  # [m]

# Standard deviations from the diagonal of H^-1. Large values mark poorly constrained axes. They only
# include the point noise, so they are optimistic.
geometry_msgs/Vector3 rotation_std_dev     # [rad]
geometry_msgs/Vector3 translation_std_dev  # [m]
