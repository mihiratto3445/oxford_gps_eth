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

// Helpers used by node.cpp: socket handling, configuration checks, GGA
// generation, position validation and covariance rotation. Separate from
// node.cpp so they can be unit tested without a ROS master.

#ifndef OXFORD_GPS_ETH_NCOM_UTILS_H
#define OXFORD_GPS_ETH_NCOM_UTILS_H

#include <stddef.h>
#include <stdint.h>
#include <sys/socket.h>
#include <unistd.h>

#include <string>

static inline double SQUARE(double x) { return x * x; }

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

// True if the port parameter fits in a UDP port number (0-65535)
bool isValidPort(int port);

// True if ip_addr is empty (listen on all addresses) or a strict dotted-quad IPv4 address
bool isValidIpAddress(const std::string &ip_addr);

// Returns a bound UDP socket fd, or -1 on error.
// The fd is closed on every failure path; on success the caller owns it.
int openSocket(const std::string &interface, const std::string &ip_addr, uint16_t port);

// Waits up to `timeout` ms for a datagram. Returns its full size (even if larger
// than `size`; at most `size` bytes are copied), 0 on timeout, or -1 on error.
int readSocket(int fd, unsigned int timeout, void *data, size_t size, sockaddr *source_ptr = NULL);

// Central meridian (degrees) of a UTM zone string from gps_common::LLtoUTM, e.g. "31U" -> 3
double getZoneMeridian(const std::string& utm_zone);

// UTM grid convergence angle (radians) at a point, given the zone's central meridian (radians)
double convergenceAngle(double latitude, double longitude, double central_meridian);

// NCOM GPS time (minutes since the GPS epoch + milliseconds) to UTC seconds since the Unix epoch
double toUtcTime(uint32_t gps_minutes, uint16_t gps_ms);

// True if latitude/longitude (radians) are in range and all three values are finite
bool isPositionValid(double latitude, double longitude, double altitude);

// Rotate the 2D covariance diag(var_x, var_y) by `angle` (radians, counter-clockwise):
// Sigma' = R * Sigma * R^T with R = [cos -sin; sin cos]
struct Covariance2D {
  double xx;
  double xy;
  double yy;
};
Covariance2D rotateDiagCovariance(double var_x, double var_y, double angle);

// Build a $GPGGA sentence (with checksum and CRLF) for NTRIP casters.
// latitude/longitude in degrees, altitude in metres, utc_time in seconds since the Unix epoch.
void generateGGAString(double latitude, double longitude, double altitude, double utc_time, std::string& gga_msg);

#endif // OXFORD_GPS_ETH_NCOM_UTILS_H
