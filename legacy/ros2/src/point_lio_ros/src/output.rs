//! Point-LIO state to ROS message conversion (pose and twist covariance).
use nalgebra::{SMatrix, UnitQuaternion};
use point_lio::{Covariance, State};
use ros_env::{builtin_interfaces, geometry_msgs, nav_msgs};

pub fn quaternion(q: &UnitQuaternion<f64>) -> geometry_msgs::msg::Quaternion {
    geometry_msgs::msg::Quaternion { x: q.i, y: q.j, z: q.k, w: q.w }
}

pub fn odometry(
    s: &State,
    covariance: &Covariance,
    at: builtin_interfaces::msg::Time,
    odom_frame: &str,
    imu_frame: &str,
) -> nav_msgs::msg::Odometry {
    let rot = *s.orientation.to_rotation_matrix().matrix();
    let body_velocity = s.orientation.inverse() * s.velocity;
    let mut j = SMatrix::<f64, 6, 30>::zeros();
    for i in 0..3 {
        j[(i, i)] = 1.;
        for k in 0..3 {
            j[(i + 3, k + 3)] = rot[(i, k)];
        }
    }
    let pose_cov = j * covariance * j.transpose();
    j.fill(0.);
    let v = body_velocity;
    let skew = [[0., -v.z, v.y], [v.z, 0., -v.x], [-v.y, v.x, 0.]];
    for i in 0..3 {
        for k in 0..3 {
            j[(i, k + 3)] = skew[i][k];
            j[(i, k + 12)] = rot[(k, i)];
        }
        j[(i + 3, i + 15)] = 1.;
    }
    let twist_cov = j * covariance * j.transpose();
    let mut m = nav_msgs::msg::Odometry::default();
    m.header.stamp = at;
    m.header.frame_id = odom_frame.to_string();
    m.child_frame_id = imu_frame.to_string();
    m.pose.pose.position = geometry_msgs::msg::Point { x: s.position.x, y: s.position.y, z: s.position.z };
    m.pose.pose.orientation = quaternion(&s.orientation);
    m.twist.twist.linear = geometry_msgs::msg::Vector3 { x: v.x, y: v.y, z: v.z };
    m.twist.twist.angular = geometry_msgs::msg::Vector3 {
        x: s.angular_velocity.x,
        y: s.angular_velocity.y,
        z: s.angular_velocity.z,
    };
    for i in 0..6 {
        for k in 0..6 {
            m.pose.covariance[i * 6 + k] = pose_cov[(i, k)];
            m.twist.covariance[i * 6 + k] = twist_cov[(i, k)];
        }
    }
    m
}
