/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2015-2020, Dataspeed Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Dataspeed Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

// ROS
#include <ros/ros.h>

// ROS messages
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/TimeReference.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>

// Tf
#include <tf/LinearMath/Quaternion.h>
#include <tf/transform_datatypes.h>

// Packet structure
#include "dispatch.h"

// UTM conversion
#include <gps_common/conversions.h>

// Ethernet
#include <arpa/inet.h>
#include <errno.h>
#include <poll.h>
#include <string.h>
#include <unistd.h>

// UINT16_MAX is not defined by default in Ubuntu Saucy
#ifndef UINT16_MAX
#define UINT16_MAX (65535)
#endif

// GPS time to UTC time
ros::Time g_gps_utc_time;
#define GPS_LEAP_SECONDS 18         // Offset to account for UTC leap seconds (need to increment when UTC changes)
#define GPS_EPOCH_OFFSET 315964800  // Offset to account for GPS / UTC epoch difference


// RAII socket owner: guarantees close() on every exit path, including
// exceptions and early returns (same pattern as the Velodyne driver's InputSocket)
class SocketFd {
public:
  SocketFd() : fd_(-1) {}
  explicit SocketFd(int fd) : fd_(fd) {}
  ~SocketFd() { reset(); }
  SocketFd(const SocketFd&) = delete;
  SocketFd& operator=(const SocketFd&) = delete;
  int get() const { return fd_; }
  void reset(int fd = -1) {
    if (fd_ >= 0) {
      close(fd_);
    }
    fd_ = fd;
  }
private:
  int fd_;
};

// Returns a bound UDP socket fd, or -1 on error.
// The fd is closed on every failure path; on success the caller owns it.
static inline int openSocket(const std::string &interface, const std::string &ip_addr, uint16_t port)
{
  // Create UDP socket
  int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd < 0) {
    ROS_ERROR("Failed to create socket: %s", strerror(errno));
    return -1;
  }

  // Allow rebinding the same port immediately after a restart
  int reuse = 1;
  if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) != 0) {
    ROS_WARN("Failed to set SO_REUSEADDR: %s", strerror(errno));
  }

  if (interface.length()) {
    if (setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, interface.c_str(), interface.length()) != 0) {
      ROS_ERROR("Failed to bind socket to interface %s: %s", interface.c_str(), strerror(errno));
      close(fd);
      return -1;
    }
  }

  sockaddr_in sock;
  memset(&sock, 0, sizeof(sock));
  sock.sin_family = AF_INET;
  sock.sin_port = htons(port);
  if (ip_addr.length()) {
    // inet_pton, not inet_aton: inet_aton silently accepts typos such as "192.168.1" (= 192.168.0.1)
    if (inet_pton(AF_INET, ip_addr.c_str(), &sock.sin_addr) != 1) {
      ROS_ERROR("Invalid ip_address parameter: '%s'", ip_addr.c_str());
      close(fd);
      return -1;
    }
  } else {
    sock.sin_addr.s_addr = INADDR_ANY;
  }

  if (bind(fd, (sockaddr*)&sock, sizeof(sock)) != 0) {
    ROS_ERROR("Failed to bind socket to port %u: %s", port, strerror(errno));
    close(fd);
    return -1;
  }

  return fd;
}

// Returns the number of bytes received, 0 on timeout, or -1 on error.
// Uses poll() rather than select(): select() is undefined for fd >= FD_SETSIZE.
static inline int readSocket(int fd, unsigned int timeout, void *data, size_t size, sockaddr *source_ptr = NULL)
{
  if (fd < 0) {
    return -1;
  }

  struct pollfd pfd;
  pfd.fd = fd;
  pfd.events = POLLIN;
  pfd.revents = 0;

  int ret = poll(&pfd, 1, (int)timeout);
  if (ret < 0) {
    if (errno == EINTR) {
      return 0; // Interrupted by a signal, treat as timeout
    }
    ROS_ERROR_THROTTLE(1.0, "poll() failed: %s", strerror(errno));
    return -1;
  }
  if (ret == 0) {
    return 0; // Timeout
  }
  if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
    ROS_ERROR_THROTTLE(1.0, "poll() reports socket error (revents=0x%x)", (unsigned)pfd.revents);
    return -1;
  }
  if (!(pfd.revents & POLLIN)) {
    return 0; // Spurious wakeup, treat as timeout
  }

  socklen_t socklen = source_ptr ? sizeof(*source_ptr) : 0;
  socklen_t *socklen_ptr = source_ptr ? &socklen : NULL;
  ssize_t n = recvfrom(fd, data, size, MSG_DONTWAIT, source_ptr, socklen_ptr);
  if (n < 0) {
    if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
      return 0; // Spurious wakeup or interrupted, treat as timeout
    }
    ROS_ERROR_THROTTLE(1.0, "recvfrom() failed: %s", strerror(errno));
    return -1;
  }
  return (int)n;
}

static inline double SQUARE(double x) { return x * x; }

#ifndef OXFORD_DISPLAY_INFO
#define OXFORD_DISPLAY_INFO 0
#endif
#if OXFORD_DISPLAY_INFO
#define OXTS_INFO(...) ROS_INFO(__VA_ARGS__)
#define OXTS_WARN(...) ROS_WARN(__VA_ARGS__)
#else
#define OXTS_INFO(...) ROS_DEBUG(__VA_ARGS__)
#define OXTS_WARN(...) ROS_DEBUG(__VA_ARGS__)
#endif

static const std::map<uint8_t, std::string> POS_MODE_MAP = {
  {MODE_NONE, "NONE"},
  {MODE_NO_DATA, "NONE"},
  {MODE_BLANKED, "NONE"},
  {MODE_SEARCH, "SEARCHING"},
  {MODE_NOT_RECOGNISED, "NONE"},
  {MODE_UNKNOWN, "NONE"},
  {MODE_DOPPLER, "DOPPLER"},
  {MODE_DOPPLER_PP, "DOPPLER"},
  {MODE_DOPPLER_GX, "DOPPLER"},
  {MODE_DOPPLER_IX, "DOPPLER"},
  {MODE_SPS, "POINT_POSITION"},
  {MODE_SPS_PP, "POINT_POSITION"},
  {MODE_SPS_GX, "POINT_POSITION"},
  {MODE_SPS_IX, "POINT_POSITION"},
  {MODE_DIFFERENTIAL, "DIFF_PSEUDORANGE"},
  {MODE_DIFFERENTIAL_PP, "DIFF_PSEUDORANGE"},
  {MODE_DIFFERENTIAL_GX, "DIFF_PSEUDORANGE"},
  {MODE_DIFFERENTIAL_IX, "DIFF_PSEUDORANGE"},
  {MODE_RTK_FLOAT, "RTK_FLOAT"},
  {MODE_RTK_FLOAT_PP, "RTK_FLOAT"},
  {MODE_RTK_FLOAT_GX, "RTK_FLOAT"},
  {MODE_RTK_FLOAT_IX, "RTK_FLOAT"},
  {MODE_RTK_INTEGER, "RTK_INTEGER"},
  {MODE_RTK_INTEGER_PP, "RTK_INTEGER"},
  {MODE_RTK_INTEGER_GX, "RTK_INTEGER"},
  {MODE_RTK_INTEGER_IX, "RTK_INTEGER"},
  {MODE_WAAS, "WAAS"},
  {MODE_OMNISTAR_VBS, "OMNISTAR_VBS"},
  {MODE_OMNISTAR_HP, "OMNISTAR_HP"},
  {MODE_OMNISTAR_XP, "OMNISTAR_XP"},
  {MODE_CDGPS, "CANADA_DGPS"},
  {MODE_PPP_CONVERGING, "PPP_CONVERGING"},
  {MODE_PPP, "PPP"}
};

static const std::map<uint8_t, std::string> NAV_STATUS_MAP = {
  {0, "INVALID"},
  {1, "IMU_ONLY"},
  {2, "INITIALIZING"},
  {3, "LOCKING"},
  {4, "READY"},
};

static inline void mapLookup(const std::map<uint8_t, std::string>& map, uint8_t key, std::string& val) {
  std::map<uint8_t, std::string>::const_iterator it = map.find(key);
  if (it != map.end()) {
    val = map.at(key);
  } else {
    val = "UNKNOWN";
  }
}

static inline double getZoneMeridian(const std::string& utm_zone)
{
  int zone_number = std::atoi(utm_zone.substr(0,2).c_str());
  return (zone_number == 0) ? 0.0 : (zone_number - 1) * 6.0 - 177.0;
}

static inline double toUtcTime(uint32_t gps_minutes, uint16_t gps_ms)
{
  return GPS_EPOCH_OFFSET - GPS_LEAP_SECONDS + 60.0 * (double)gps_minutes + 0.001 * (double)gps_ms;
}

static inline void generateGGAString(double latitude, double longitude, double altitude, const ros::Time& utc_time, std::string& gga_msg)
{
  std::stringstream msg;
  std::stringstream gga_payload;

  // Round to the printed precision (0.001 min) before splitting into degrees and
  // minutes, so a value just below a whole degree carries into the degrees field
  // instead of printing as an invalid "dd60.000"
  const long long lat_mmin = llround(fabs(latitude) * 60000.0);
  const long long lon_mmin = llround(fabs(longitude) * 60000.0);
  int lat_deg = (int)(lat_mmin / 60000);
  double lat_min = (double)(lat_mmin % 60000) / 1000.0;
  int lon_deg = (int)(lon_mmin / 60000);
  double lon_min = (double)(lon_mmin % 60000) / 1000.0;

  // Integer arithmetic: the floating-point fmod() chain truncated exact seconds
  // to the previous second
  const long long sec_of_day = (llround(utc_time.toSec() * 1000.0) / 1000) % 86400;
  int utc_hours = (int)(sec_of_day / 3600);
  int utc_minutes = (int)((sec_of_day % 3600) / 60);
  int utc_secs = (int)(sec_of_day % 60);

  gga_payload.precision(3);
  gga_payload << std::setfill('0');
  gga_payload << "GPGGA," << std::setw(2) << (int)utc_hours << std::setw(2) << (int)utc_minutes << std::setw(2) << (int)utc_secs << ",";
  gga_payload << std::setw(2) << lat_deg << std::fixed << std::setw(6) << lat_min;

  if (latitude > 0) {
    gga_payload << ",N,";
  } else {
    gga_payload << ",S,";
  }

  gga_payload << std::setw(3) << lon_deg << std::fixed << std::setw(6) << lon_min;
  if (longitude > 0) {
    gga_payload << ",E,";
  } else {
    gga_payload << ",W,";
  }

  gga_payload.precision(1);
  gga_payload << "1,4,1.5,";
  gga_payload << std::setfill('0');
  gga_payload << std::fixed << std::setw(4) << altitude;
  gga_payload << ",M,0,M,,";

  uint8_t checksum = 0;
  for (size_t i = 0; i < gga_payload.str().size(); i++) {
    checksum ^= gga_payload.str()[i];
  }

  msg << "$" << gga_payload.str() << "*" << std::hex << std::setfill('0') << std::setw(2) << std::uppercase << (int)checksum << "\r\n";
  gga_msg = msg.str();
}

static inline void handlePacket(const Packet *packet, ros::Publisher &pub_fix, ros::Publisher &pub_vel,
                                ros::Publisher &pub_imu, ros::Publisher &pub_odom, ros::Publisher &pub_pos_type,
                                ros::Publisher &pub_nav_status, ros::Publisher &pub_gps_time_ref, ros::Publisher& pub_gga,
                                const std::string & frame_id_gps, const std::string &frame_id_vel, const std::string &frame_id_odom)
{
  static uint8_t fix_status = sensor_msgs::NavSatStatus::STATUS_FIX;
  static uint8_t position_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  static double position_stddev[3];
  static uint8_t velocity_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  static double velocity_stddev[3];
  static uint8_t orientation_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  static double orientation_stddev[3];
  static uint8_t pos_mode = 0;
  static int none_type_count = 0;

  ros::Time stamp = ros::Time::now();

  switch (packet->channel) {
    case 0:
      if (packet->chan.chan0.position_mode != MODE_NONE) {
        pos_mode = packet->chan.chan0.position_mode;
        none_type_count = 0;
      } else {
        if (none_type_count > 2) {
          none_type_count = 0;
          pos_mode = MODE_NONE;
        } else {
          none_type_count++;
        }
      }

      if (packet->chan.chan0.gps_minutes > 1000) { // Documentation says invalid if < 1000
        sensor_msgs::TimeReference gps_time_ref_msg;
        gps_time_ref_msg.source = "gps";
        gps_time_ref_msg.header.stamp = stamp;
        g_gps_utc_time = ros::Time(toUtcTime(packet->chan.chan0.gps_minutes, packet->time));
        gps_time_ref_msg.time_ref = g_gps_utc_time;
        pub_gps_time_ref.publish(gps_time_ref_msg);
      }

      switch (pos_mode) {
        case MODE_DIFFERENTIAL:
        case MODE_DIFFERENTIAL_PP:
        case MODE_DIFFERENTIAL_GX:
        case MODE_DIFFERENTIAL_IX:
        case MODE_RTK_FLOAT:
        case MODE_RTK_FLOAT_PP:
        case MODE_RTK_FLOAT_GX:
        case MODE_RTK_FLOAT_IX:
        case MODE_RTK_INTEGER:
        case MODE_RTK_INTEGER_PP:
        case MODE_RTK_INTEGER_GX:
        case MODE_RTK_INTEGER_IX:
          fix_status = sensor_msgs::NavSatStatus::STATUS_GBAS_FIX;
          break;
        case MODE_OMNISTAR_VBS:
        case MODE_OMNISTAR_HP:
        case MODE_OMNISTAR_XP:
        case MODE_WAAS:
        case MODE_CDGPS:
          fix_status = sensor_msgs::NavSatStatus::STATUS_SBAS_FIX;
          break;
        case MODE_SPS:
        case MODE_SPS_PP:
        case MODE_SPS_GX:
        case MODE_SPS_IX:
          fix_status = sensor_msgs::NavSatStatus::STATUS_FIX;
          break;
        case MODE_NONE:
        case MODE_SEARCH:
        case MODE_DOPPLER:
        case MODE_NO_DATA:
        case MODE_BLANKED:
        case MODE_NOT_RECOGNISED:
        case MODE_UNKNOWN:
        default:
          fix_status = sensor_msgs::NavSatStatus::STATUS_NO_FIX;
          break;
      }
      OXTS_INFO("Num Sats: %u, Position mode: %u, Velocity mode: %u, Orientation mode: %u",
                packet->chan.chan0.num_sats,
                packet->chan.chan0.position_mode,
                packet->chan.chan0.velocity_mode,
                packet->chan.chan0.orientation_mode);
      break;
    case 3:
      if (packet->chan.chan3.age < 150) {
        position_stddev[0] = (double)packet->chan.chan3.acc_position_east * 1e-3;
        position_stddev[1] = (double)packet->chan.chan3.acc_position_north * 1e-3;
        position_stddev[2] = (double)packet->chan.chan3.acc_position_down * 1e-3;
        position_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
        OXTS_INFO("Position accuracy: North: %umm, East: %umm, Down: %umm",
                  packet->chan.chan3.acc_position_north,
                  packet->chan.chan3.acc_position_east,
                  packet->chan.chan3.acc_position_down);
      } else {
        position_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      }
      break;
    case 4:
      if (packet->chan.chan4.age < 150) {
        velocity_stddev[0] = (double)packet->chan.chan4.acc_velocity_east * 1e-3;
        velocity_stddev[1] = (double)packet->chan.chan4.acc_velocity_north * 1e-3;
        velocity_stddev[2] = (double)packet->chan.chan4.acc_velocity_down * 1e-3;
        velocity_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
        OXTS_INFO("Velocity accuracy: North: %umm/s, East: %umm/s, Down: %umm/s",
                  packet->chan.chan4.acc_velocity_north,
                  packet->chan.chan4.acc_velocity_east,
                  packet->chan.chan4.acc_velocity_down);
      } else {
        velocity_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      }
      break;

    case 5:
      if (packet->chan.chan5.age < 150) {
        orientation_stddev[0] = (double)packet->chan.chan5.acc_roll * 1e-5;
        orientation_stddev[1] = (double)packet->chan.chan5.acc_pitch * 1e-5;
        orientation_stddev[2] = (double)packet->chan.chan5.acc_heading * 1e-5;
        orientation_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
        OXTS_INFO("Orientation accuracy: Heading: %frad, Pitch: %frad, Roll: %frad",
                  (double)packet->chan.chan5.acc_heading * 1e-5,
                  (double)packet->chan.chan5.acc_pitch * 1e-5,
                  (double)packet->chan.chan5.acc_roll * 1e-5);
      } else {
        orientation_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      }
      break;
    case 23:
      OXTS_INFO("Delay: %ums", packet->chan.chan23.delay_ms);
      break;
    case 27:
      OXTS_INFO("Heading quality: %u", packet->chan.chan27.heading_quality);
      break;
    case 37:
      if (packet->chan.chan37.valid) {
          OXTS_INFO("Heading Misalignment: Angle: %frad, Accuracy: %frad",
                    (double)packet->chan.chan37.heading_misalignment_angle * 1e-4,
                    (double)packet->chan.chan37.heading_misalignment_accuracy * 1e-4);
        }
      break;
    case 48:
      OXTS_INFO("HDOP: %0.1f, PDOP: %0.1f",
                (double)packet->chan.chan48.HDOP * 1e-1,
                (double)packet->chan.chan48.PDOP * 1e-1);
      break;
  }
  std_msgs::String str_msg;
  mapLookup(POS_MODE_MAP, pos_mode, str_msg.data);
  pub_pos_type.publish(str_msg);
  mapLookup(NAV_STATUS_MAP, packet->nav_status, str_msg.data);
  pub_nav_status.publish(str_msg);

  // The 8-bit additive checksum lets roughly 1 in 256 corrupted datagrams through;
  // never publish (or do float->int conversions on) a non-finite or impossible position
  const bool position_valid = std::isfinite(packet->latitude) && std::isfinite(packet->longitude) &&
                              std::isfinite(packet->altitude) && fabs(packet->latitude) <= M_PI_2 &&
                              fabs(packet->longitude) <= M_PI;

  if (packet->nav_status == 4 && !position_valid) {
    ROS_WARN_THROTTLE(1.0, "Discarding packet with invalid position");
  } else if (packet->nav_status == 4) {
    // Convert lat/lon into UTM x, y, and zone
    double utm_x;
    double utm_y;
    std::string utm_zone;
    gps_common::LLtoUTM(180.0 / M_PI * packet->latitude, 180.0 / M_PI * packet->longitude, utm_y, utm_x, utm_zone);

    // Generate GPGGA message to send to NTRIP casters that require it to maintain a connection
    std_msgs::String gga_msg;
    generateGGAString(180.0 / M_PI * packet->latitude, 180.0 / M_PI * packet->longitude, packet->altitude, g_gps_utc_time, gga_msg.data);
    pub_gga.publish(gga_msg);

    // Compute convergence angle and heading in ENU and UTM grid
    double central_meridian = M_PI / 180.0 * getZoneMeridian(utm_zone);
    double convergence_angle = atan(tan(packet->longitude - central_meridian) * sin(packet->latitude));
    double enu_heading = M_PI_2 - (double)packet->heading * 1e-6;
    double grid_heading = enu_heading + convergence_angle;

    // Compute local frame velocity for odometry message
    double east_vel = (double)packet->vel_east * 1e-4;
    double north_vel = (double)packet->vel_north * 1e-4;
    double local_x_vel = east_vel * cos(enu_heading) + north_vel * sin(enu_heading);
    double local_y_vel = -east_vel * sin(enu_heading) + north_vel * cos(enu_heading);

    sensor_msgs::NavSatFix msg_fix;
    msg_fix.header.stamp = stamp;
    msg_fix.header.frame_id = frame_id_gps;
    msg_fix.latitude = packet->latitude * (180 / M_PI);
    msg_fix.longitude = packet->longitude * (180 / M_PI);
    msg_fix.altitude = packet->altitude;
    msg_fix.status.status = fix_status;
    msg_fix.status.service = sensor_msgs::NavSatStatus::SERVICE_GPS;
    msg_fix.position_covariance_type = position_covariance_type;
    if (position_covariance_type > sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
      msg_fix.position_covariance[0] = SQUARE(position_stddev[0]); // x
      msg_fix.position_covariance[4] = SQUARE(position_stddev[1]); // y
      msg_fix.position_covariance[8] = SQUARE(position_stddev[2]); // z
    }
    pub_fix.publish(msg_fix);

    geometry_msgs::TwistWithCovarianceStamped msg_vel;
    msg_vel.header.stamp = stamp;
    msg_vel.header.frame_id = frame_id_vel;
    msg_vel.twist.twist.linear.x = east_vel;
    msg_vel.twist.twist.linear.y = north_vel;
    msg_vel.twist.twist.linear.z = (double)packet->vel_down * -1e-4;
    if (velocity_covariance_type > sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
      msg_vel.twist.covariance[0] =  SQUARE(velocity_stddev[0]); // x
      msg_vel.twist.covariance[7] =  SQUARE(velocity_stddev[1]); // y
      msg_vel.twist.covariance[14] = SQUARE(velocity_stddev[2]); // z
    }
    pub_vel.publish(msg_vel);

    tf::Quaternion q;
    q.setRPY((double)packet->roll * 1e-6, (double)packet->pitch * 1e-6, enu_heading);
    sensor_msgs::Imu msg_imu;
    msg_imu.header.stamp = stamp;
    msg_imu.header.frame_id = frame_id_gps;
    msg_imu.linear_acceleration.x = (double)packet->accel_x *  1e-4;
    msg_imu.linear_acceleration.y = (double)packet->accel_y *  1e-4;
    msg_imu.linear_acceleration.z = (double)packet->accel_z * -1e-4;
    msg_imu.angular_velocity.x = (double)packet->gyro_x *  1e-5;
    msg_imu.angular_velocity.y = (double)packet->gyro_y *  1e-5;
    msg_imu.angular_velocity.z = (double)packet->gyro_z * -1e-5;
    msg_imu.orientation.w = q.w();
    msg_imu.orientation.x = q.x();
    msg_imu.orientation.y = q.y();
    msg_imu.orientation.z = q.z();
    if (orientation_covariance_type > sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
      msg_imu.orientation_covariance[0] = SQUARE(orientation_stddev[0]); // x
      msg_imu.orientation_covariance[4] = SQUARE(orientation_stddev[1]); // y
      msg_imu.orientation_covariance[8] = SQUARE(orientation_stddev[2]); // z
    }
    pub_imu.publish(msg_imu);

    // Project position standard deviations into UTM frame, accounting for convergence angle
    double std_east = position_stddev[0];
    double std_north = position_stddev[1];
    double std_x = std_east * cos(convergence_angle) - std_north * sin(convergence_angle);
    double std_y = std_east * sin(convergence_angle) + std_north * cos(convergence_angle);

    // Project velocity standard deviations into local frame
    double std_east_vel = velocity_stddev[0];
    double std_north_vel = velocity_stddev[1];
    double std_x_vel =  std_east_vel * cos(enu_heading) + std_north_vel * sin(enu_heading);
    double std_y_vel = -std_east_vel * sin(enu_heading) + std_north_vel * cos(enu_heading);

    nav_msgs::Odometry msg_odom;
    msg_odom.header.stamp = stamp;
    msg_odom.header.frame_id = "utm";
    msg_odom.child_frame_id = frame_id_odom;
    msg_odom.pose.pose.position.x = utm_x;
    msg_odom.pose.pose.position.y = utm_y;
    msg_odom.pose.pose.orientation = tf::createQuaternionMsgFromYaw(grid_heading);
    if (position_covariance_type > sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
      msg_odom.pose.covariance[0*6 + 0] = SQUARE(std_x);
      msg_odom.pose.covariance[1*6 + 1] = SQUARE(std_y);
      msg_odom.pose.covariance[5*6 + 5] = SQUARE(orientation_stddev[2]);
    }
    msg_odom.twist.twist.linear.x = local_x_vel;
    msg_odom.twist.twist.linear.y = local_y_vel;
    msg_odom.twist.twist.angular.z = msg_imu.angular_velocity.z;
    if (velocity_covariance_type > sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
      msg_odom.twist.covariance[0*6 + 0] = SQUARE(std_x_vel);
      msg_odom.twist.covariance[1*6 + 1] = SQUARE(std_y_vel);
    }
    pub_odom.publish(msg_odom);

  } else {
    OXTS_WARN("Nav Status: %u", packet->nav_status);
  }
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "oxford_gps");
  ros::NodeHandle node;
  ros::NodeHandle priv_nh("~");

  std::string interface = "";
  priv_nh.getParam("interface", interface);

  std::string ip_addr = "";
  priv_nh.getParam("ip_address", ip_addr);

  int port = 3000;
  priv_nh.getParam("port", port);

  std::string frame_id_gps = "gps";
  priv_nh.getParam("frame_id_gps", frame_id_gps);

  std::string frame_id_vel = "enu";
  priv_nh.getParam("frame_id_vel", frame_id_vel);

  std::string frame_id_odom = "base_footprint";
  priv_nh.getParam("frame_id_odom", frame_id_odom);

  // Validate configuration: bad parameters are permanent errors, fail fast
  if (port < 0 || port > UINT16_MAX) {
    ROS_FATAL("Port %d out of range (0-%u)", port, UINT16_MAX);
    return 1;
  }
  in_addr addr_check;
  if (ip_addr.length() && inet_pton(AF_INET, ip_addr.c_str(), &addr_check) != 1) {
    ROS_FATAL("Invalid ip_address parameter: '%s'", ip_addr.c_str());
    return 1;
  }

  if (interface.length() && ip_addr.length()) {
    ROS_INFO("Preparing to listen on interface %s port %d and IP %s", interface.c_str(), port, ip_addr.c_str());
  } else if (interface.length()) {
    ROS_INFO("Preparing to listen on interface %s port %d", interface.c_str(), port);
  } else if (ip_addr.length()) {
    ROS_INFO("Preparing to listen on %s:%d", ip_addr.c_str(), port);
  } else {
    ROS_INFO("Preparing to listen on port %d", port);
  }

  // Retry until the socket opens or shutdown is requested: a transient bind
  // failure (previous instance still shutting down, network not up yet at
  // boot) must not kill the node. SocketFd guarantees cleanup on every path.
  SocketFd fd;
  while (ros::ok()) {
    fd.reset(openSocket(interface, ip_addr, port));
    if (fd.get() >= 0) {
      break;
    }
    ROS_WARN("Failed to open socket, retrying in 1 second");
    ros::WallDuration(1.0).sleep();
  }
  if (!ros::ok()) {
    return 0;
  }

  // Setup Publishers
  ros::Publisher pub_fix = node.advertise<sensor_msgs::NavSatFix>("gps/fix", 2);
  ros::Publisher pub_vel = node.advertise<geometry_msgs::TwistWithCovarianceStamped>("gps/vel", 2);
  ros::Publisher pub_imu = node.advertise<sensor_msgs::Imu>("imu/data", 2);
  ros::Publisher pub_odom = node.advertise<nav_msgs::Odometry>("gps/odom", 2);
  ros::Publisher pub_pos_type = node.advertise<std_msgs::String>("gps/pos_type", 2);
  ros::Publisher pub_nav_status = node.advertise<std_msgs::String>("gps/nav_status", 2);
  ros::Publisher pub_gps_time_ref = node.advertise<sensor_msgs::TimeReference>("gps/time_ref", 2);
  ros::Publisher pub_gga = node.advertise<std_msgs::String>("gps/gga", 2);

  // Variables
  Packet packet;
  sockaddr source;
  bool first = true;

  // Loop until shutdown
  while (ros::ok()) {
    const int bytes = readSocket(fd.get(), 10, &packet, sizeof(packet), &source);
    if (bytes == (int)sizeof(packet)) {
      if (validatePacket(&packet)) {
        if (first) {
          first = false;
          ROS_INFO("Connected to Oxford GPS at %s:%u", inet_ntoa(((sockaddr_in*)&source)->sin_addr), ntohs(((sockaddr_in*)&source)->sin_port));
        }
        handlePacket(&packet, pub_fix, pub_vel, pub_imu, pub_odom, pub_pos_type, pub_nav_status, pub_gps_time_ref, pub_gga, frame_id_gps, frame_id_vel, frame_id_odom);
      }
    }

    // Handle callbacks
    ros::spinOnce();
  }

  // Socket closed by SocketFd destructor
  return 0;
}
