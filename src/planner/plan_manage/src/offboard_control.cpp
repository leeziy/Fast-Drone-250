// 50 Hz 定时器统一发送 MAVLink 2 设定值和最新里程计。
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <Eigen/Geometry>
#include <mavlink/v2.0/common/mavlink.h>

#include <arpa/inet.h>
#include <pthread.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>

#include <plan_env/trace_marker.h>
/********** WCET **********/
#include <signal.h>
#include <stdio.h>
#include <atomic>
std::atomic<double> wcet{0.0};
void SigHandle(int sig)
{
    if (sig == SIGUSR1)
    {
        wcet.store(0.0);
        ROS_WARN("Received SIGUSR1: WCET records cleared!");
        return;
    }
}
/**************************/

class OffboardControl
{
  using Command = quadrotor_msgs::PositionCommand;
  using Odom = nav_msgs::Odometry;
  using Clock = std::chrono::steady_clock;

public:
  ~OffboardControl()
  {
    if (socket_ >= 0)
      close(socket_);
  }

  bool init()
  {
    ros::NodeHandle params("~");
    sockaddr_in local{};
    if (!readAddress(params, "udp_local", 14554, local) ||
        !readAddress(params, "udp_remote", 14553, remote_))
      return false;

    source_system_ = params.param("mav_source_system", 245);
    source_component_ = params.param("mav_source_component", 190);
    target_system_ = params.param("mav_target_system", 1);
    target_component_ = params.param("mav_target_component", 1);
    if (source_system_ < 1 || source_system_ > 255 ||
        source_component_ < 1 || source_component_ > 255 ||
        target_system_ < 0 || target_system_ > 255 ||
        target_component_ < 0 || target_component_ > 255)
    {
      ROS_FATAL("Invalid MAVLink source (1-255) or target (0-255) ID");
      return false;
    }

    socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (socket_ < 0 || bind(socket_, reinterpret_cast<sockaddr*>(&local), sizeof(local)) < 0)
    {
      ROS_FATAL("Cannot open or bind UDP socket: %s", std::strerror(errno));
      return false;
    }

    // 首次收到 READY 前使用 ENU 悬停指令，其他字段默认为零。
    latest_pc_.position.z = HOVER_ALT;
    const auto topic = params.param<std::string>("odom_topic", "/Odometry");
    cmd_sub_ = nh_.subscribe("/position_cmd", 1, &OffboardControl::pcCb, this);
    odom_sub_ = nh_.subscribe(topic, 1, &OffboardControl::odometryCb, this);
    // 定时器：50 Hz
    timer_ = nh_.createTimer(ros::Duration(1.0 / HZ),
                             &OffboardControl::timerCb, this);

    ROS_INFO("OffboardControl: MAVLink 2 UDP port %u -> %s:%u, odometry %s",
             ntohs(local.sin_port), inet_ntoa(remote_.sin_addr), ntohs(remote_.sin_port),
             odom_sub_.getTopic().c_str());
    return true;
  }

private:
  static constexpr double HZ         = 50.0;
  static constexpr double HOVER_ALT  = 2.0;
  ros::NodeHandle nh_;
  ros::Subscriber cmd_sub_, odom_sub_;
  ros::Timer timer_;
  int socket_ = -1;
  sockaddr_in remote_{};
  int source_system_, source_component_, target_system_, target_component_;
  const Clock::time_point start_ = Clock::now();

  Odom::ConstPtr pending_odom_;
  bool control_mode_ = false;
  Command latest_pc_;

  static bool readAddress(ros::NodeHandle& params, const std::string& prefix,
                          int default_port, sockaddr_in& addr)
  {
    const auto host = params.param<std::string>(prefix + "_host", "127.0.0.1");
    const int port = params.param(prefix + "_port", default_port);
    addr.sin_family = AF_INET;
    if (port < 1 || port > 65535 || inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1)
    {
      ROS_FATAL("Invalid %s IPv4 address or port: %s:%d", prefix.c_str(), host.c_str(), port);
      return false;
    }
    addr.sin_port = htons(port);
    return true;
  }

  // ---------- PositionCommand 回调 ----------
  void pcCb(const quadrotor_msgs::PositionCommand::ConstPtr& msg)
  {
    if (msg->trajectory_flag == quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY)
    {
      if (!control_mode_)
      {
        ROS_INFO("OffboardControl: READY command received, switching to control mode");
      }
      control_mode_ = true;
      latest_pc_ = *msg;
    }
    else
    {
      // 其余状态（EMPTY / COMPLETED / ABORT 等）全部忽略
      ROS_INFO("OffboardControl: ignore PositionCommand with flag %d", msg->trajectory_flag);
    }
  }

  void odometryCb(const Odom::ConstPtr& msg)
  {
    pending_odom_ = msg;
  }

  void sendPacket(const mavlink_message_t& msg)
  {
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const auto len = mavlink_msg_to_send_buffer(buffer, &msg);
    if (sendto(socket_, buffer, len, MSG_DONTWAIT,
               reinterpret_cast<const sockaddr*>(&remote_), sizeof(remote_)) < 0)
    {
      const int error = errno;
      ROS_WARN_THROTTLE(1.0, "MAVLink message %u send failed: %s",
                        static_cast<unsigned>(msg.msgid), std::strerror(error));
    }
  }

  void sendSetpointLocalNED()
  {
    const auto& pc = latest_pc_;
    mavlink_set_position_target_local_ned_t sp{};
    sp.time_boot_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - start_).count();
    sp.target_system = target_system_;
    sp.target_component = target_component_;
    sp.coordinate_frame = MAV_FRAME_LOCAL_NED;
    sp.type_mask = 0;
    // 世界坐标 ENU -> NED
    sp.x = pc.position.y;
    sp.y = pc.position.x;
    sp.z = -pc.position.z;
    sp.vx = pc.velocity.y;
    sp.vy = pc.velocity.x;
    sp.vz = -pc.velocity.z;
    sp.afx = pc.acceleration.y;
    sp.afy = pc.acceleration.x;
    sp.afz = -pc.acceleration.z;
    sp.yaw = std::remainder(M_PI_2 - pc.yaw, 2.0 * M_PI);
    sp.yaw_rate = -pc.yaw_dot;

    mavlink_message_t msg{};
    mavlink_msg_set_position_target_local_ned_encode(source_system_, source_component_, &msg, &sp);
    sendPacket(msg);
  }

  void sendOdometry(const Odom& odom)
  {
    const auto& pose = odom.pose.pose;
    const auto& twist = odom.twist.twist;
    const auto& q = pose.orientation;
    Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
    if (!orientation.coeffs().allFinite() || orientation.squaredNorm() < 1e-24)
    {
      ROS_WARN_THROTTLE(1.0, "Skipping odometry with invalid quaternion");
      return;
    }

    // R_NED_FRD = R_NED_ENU * R_ENU_FLU * R_FLU_FRD
    const Eigen::Matrix3d ned_enu = (Eigen::Matrix3d() << 0, 1, 0, 1, 0, 0, 0, 0, -1).finished();
    const Eigen::DiagonalMatrix<double, 3> flu_frd(1, -1, -1);
    Eigen::Quaterniond attitude(ned_enu * orientation.normalized().toRotationMatrix() * flu_frd);
    attitude.normalize();

    mavlink_odometry_t data{};
    data.time_usec = (odom.header.stamp.isZero() ? ros::WallTime::now().toNSec()
                                                 : odom.header.stamp.toNSec()) / 1000;
    data.frame_id = MAV_FRAME_LOCAL_NED;
    data.child_frame_id = MAV_FRAME_BODY_FRD;
    data.x = pose.position.y;
    data.y = pose.position.x;
    data.z = -pose.position.z;
    data.q[0] = attitude.w();
    data.q[1] = attitude.x();
    data.q[2] = attitude.y();
    data.q[3] = attitude.z();
    // FAST-LIO 的 twist 已经在机体系中，只需 FLU -> FRD。
    data.vx = twist.linear.x;
    data.vy = -twist.linear.y;
    data.vz = -twist.linear.z;
    data.rollspeed = twist.angular.x;
    data.pitchspeed = -twist.angular.y;
    data.yawspeed = -twist.angular.z;
    for (int i = 0; i < 21; ++i)
    {
      data.pose_covariance[i] = std::numeric_limits<float>::quiet_NaN();
      data.velocity_covariance[i] = std::numeric_limits<float>::quiet_NaN();
    }
    data.estimator_type = MAV_ESTIMATOR_TYPE_VISION;

    mavlink_message_t msg{};
    mavlink_msg_odometry_encode(source_system_, source_component_, &msg, &data);
    sendPacket(msg);
  }

  // ---------- 定时发布 ----------
  void timerCb(const ros::TimerEvent&)
  {
    ego_planner::TraceMarkerScope trace_marker{0x11111270};
    auto t0 = std::chrono::steady_clock::now();
    sendSetpointLocalNED();
    if (pending_odom_)
    {
      sendOdometry(*pending_odom_);
      pending_odom_.reset();
    }
    auto t1 = std::chrono::steady_clock::now();
    double t_loop = std::chrono::duration<double>(t1 - t0).count();
    double t_loop_old = wcet.load(std::memory_order_relaxed);
    while (t_loop > t_loop_old && !wcet.compare_exchange_weak(t_loop_old, t_loop)) {}
  }
};

int main(int argc, char** argv)
{
  pthread_setname_np(pthread_self(), "offboard_ros");
  ros::init(argc, argv, "OffboardControl");
  OffboardControl node;
  if (!node.init())
    return 1;
  pthread_setname_np(pthread_self(), "offboard_main");
  signal(SIGUSR1, SigHandle);
  ros::spin();
  double worst = wcet.load();
  // ROS_WARN("=== offboard_main WCET: %.0f us ===", worst * 1000000);
  printf("=== offboard_main WCET: %.0f us ===\n", worst * 1000000);
  return 0;
}
