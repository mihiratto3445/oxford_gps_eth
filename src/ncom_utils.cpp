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

#include "ncom_utils.h"

#include <ros/console.h>

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <poll.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <sstream>

// GPS time to UTC time
#define GPS_LEAP_SECONDS 18         // Offset to account for UTC leap seconds (need to increment when UTC changes)
#define GPS_EPOCH_OFFSET 315964800  // Offset to account for GPS / UTC epoch difference

// True if the port parameter fits in a UDP port number
bool isValidPort(int port)
{
  return port >= 0 && port <= 65535;
}

// True if ip_addr is empty (listen on all addresses) or a strict dotted-quad IPv4 address.
// inet_pton, not inet_aton: inet_aton silently accepts typos such as "192.168.1" (= 192.168.0.1)
bool isValidIpAddress(const std::string &ip_addr)
{
  if (ip_addr.empty()) {
    return true;
  }
  if (ip_addr.find('\0') != std::string::npos) {
    return false; // c_str() would silently drop everything after the NUL
  }
  in_addr addr;
  return inet_pton(AF_INET, ip_addr.c_str(), &addr) == 1;
}

// Returns a bound UDP socket fd, or -1 on error.
// The fd is closed on every failure path; on success the caller owns it.
int openSocket(const std::string &interface, const std::string &ip_addr, uint16_t port)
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

// Returns the size of the received datagram, 0 on timeout, or -1 on error.
// At most `size` bytes are copied into `data`. On Linux the return value is the
// full datagram length even when it was truncated, so a caller that requires an
// exact size also rejects oversized datagrams.
// Uses poll() rather than select(): select() is undefined for fd >= FD_SETSIZE.
int readSocket(int fd, unsigned int timeout, void *data, size_t size, sockaddr *source_ptr)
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
  if (pfd.revents & POLLERR) {
    // Reading SO_ERROR clears the pending error (e.g. ECONNREFUSED from an ICMP
    // port-unreachable); without this poll() reports POLLERR forever
    int err = 0;
    socklen_t len = sizeof(err);
    if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) != 0) {
      err = errno;
    }
    ROS_ERROR_THROTTLE(1.0, "Socket error: %s", strerror(err));
    return -1;
  }
  if (pfd.revents & (POLLHUP | POLLNVAL)) {
    ROS_ERROR_THROTTLE(1.0, "poll() reports socket error (revents=0x%x)", (unsigned)pfd.revents);
    return -1;
  }
  if (!(pfd.revents & POLLIN)) {
    return 0; // Spurious wakeup, treat as timeout
  }

  int flags = MSG_DONTWAIT;
#ifdef MSG_TRUNC
  flags |= MSG_TRUNC; // Report the real datagram length so oversized datagrams are not mistaken for packets
#endif
  socklen_t socklen = source_ptr ? sizeof(*source_ptr) : 0;
  socklen_t *socklen_ptr = source_ptr ? &socklen : NULL;
  ssize_t n = recvfrom(fd, data, size, flags, source_ptr, socklen_ptr);
  if (n < 0) {
    if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
      return 0; // Spurious wakeup or interrupted, treat as timeout
    }
    ROS_ERROR_THROTTLE(1.0, "recvfrom() failed: %s", strerror(errno));
    return -1;
  }
  return (int)n;
}

// Central meridian (degrees) of the UTM zone string produced by gps_common::LLtoUTM, e.g. "31U" -> 3
double getZoneMeridian(const std::string& utm_zone)
{
  int zone_number = std::atoi(utm_zone.substr(0,2).c_str());
  return (zone_number == 0) ? 0.0 : (zone_number - 1) * 6.0 - 177.0;
}

// UTM grid convergence angle (radians) at a point, given the zone's central meridian (radians)
double convergenceAngle(double latitude, double longitude, double central_meridian)
{
  return atan(tan(longitude - central_meridian) * sin(latitude));
}

// NCOM GPS time (minutes since the GPS epoch + milliseconds) to UTC seconds since the Unix epoch
double toUtcTime(uint32_t gps_minutes, uint16_t gps_ms)
{
  return GPS_EPOCH_OFFSET - GPS_LEAP_SECONDS + 60.0 * (double)gps_minutes + 0.001 * (double)gps_ms;
}

// The 8-bit additive checksum lets roughly 1 in 256 corrupted datagrams through;
// never publish (or do float->int conversions on) a non-finite or impossible position.
// Latitude and longitude are in radians.
bool isPositionValid(double latitude, double longitude, double altitude)
{
  return std::isfinite(latitude) && std::isfinite(longitude) && std::isfinite(altitude) &&
         fabs(latitude) <= M_PI_2 && fabs(longitude) <= M_PI;
}

// Rotate the 2D covariance diag(var_x, var_y) by `angle` (radians, counter-clockwise):
// Sigma' = R * Sigma * R^T with R = [cos -sin; sin cos].
// Unlike rotating the standard deviations as a vector, this is exact, keeps the
// result positive semi-definite and fills the off-diagonal term.
Covariance2D rotateDiagCovariance(double var_x, double var_y, double angle)
{
  const double c = cos(angle);
  const double s = sin(angle);
  Covariance2D out;
  out.xx = c * c * var_x + s * s * var_y;
  out.yy = s * s * var_x + c * c * var_y;
  out.xy = c * s * (var_x - var_y);
  return out;
}

// Build a $GPGGA sentence (with checksum and CRLF) for NTRIP casters.
// latitude/longitude in degrees, altitude in metres, utc_time in seconds since the Unix epoch.
void generateGGAString(double latitude, double longitude, double altitude, double utc_time, std::string& gga_msg)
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
  const long long sec_of_day = (llround(utc_time * 1000.0) / 1000) % 86400;
  int utc_hours = (int)(sec_of_day / 3600);
  int utc_minutes = (int)((sec_of_day % 3600) / 60);
  int utc_secs = (int)(sec_of_day % 60);

  gga_payload.precision(3);
  gga_payload << std::setfill('0');
  gga_payload << "GPGGA," << std::setw(2) << utc_hours << std::setw(2) << utc_minutes << std::setw(2) << utc_secs << ",";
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

  const std::string payload = gga_payload.str();
  uint8_t checksum = 0;
  for (size_t i = 0; i < payload.size(); i++) {
    checksum ^= (uint8_t)payload[i];
  }

  msg << "$" << payload << "*" << std::hex << std::setfill('0') << std::setw(2) << std::uppercase << (int)checksum << "\r\n";
  gga_msg = msg.str();
}
