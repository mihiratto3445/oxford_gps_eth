/*********************************************************************
 * C++ unit test for ncom_utils.h
 * Sockets, configuration checks, GGA generation, position validation
 * and covariance rotation, including edge and boundary cases.
 * Needs no ROS master.
 *********************************************************************/

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <dirent.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <string.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <cfloat>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

// File under test
#include "../src/ncom_utils.h"

// ros::Time, for the throttled error logging in ncom_utils
#include <ros/time.h>

// Packet structure, to size datagrams like the node does
#include "../src/dispatch.h"

namespace {

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double Inf = std::numeric_limits<double>::infinity();

// Count open file descriptors of this process (to detect fd leaks)
int countOpenFds() {
  int count = 0;
  DIR *dir = opendir("/proc/self/fd");
  if (!dir) {
    return -1;
  }
  while (readdir(dir)) {
    count++;
  }
  closedir(dir);
  return count;
}

bool fdIsOpen(int fd) {
  return fcntl(fd, F_GETFD) != -1;
}

// Local port a socket is bound to
uint16_t boundPort(int fd) {
  sockaddr_in addr;
  socklen_t len = sizeof(addr);
  if (getsockname(fd, (sockaddr*)&addr, &len) != 0) {
    return 0;
  }
  return ntohs(addr.sin_port);
}

bool sendTo(uint16_t port, const void *data, size_t size) {
  int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd < 0) {
    return false;
  }
  sockaddr_in dst;
  memset(&dst, 0, sizeof(dst));
  dst.sin_family = AF_INET;
  dst.sin_port = htons(port);
  inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);
  ssize_t n = sendto(fd, data, size, 0, (sockaddr*)&dst, sizeof(dst));
  close(fd);
  return n == (ssize_t)size;
}

double wallSec() {
  timeval tv;
  gettimeofday(&tv, NULL);
  return tv.tv_sec + 1e-6 * tv.tv_usec;
}

// Verify the "*hh" NMEA checksum of a sentence
bool ggaChecksumValid(const std::string &gga) {
  if (gga.size() < 6 || gga[0] != '$') {
    return false;
  }
  const size_t star = gga.find('*');
  if (star == std::string::npos || star + 3 > gga.size()) {
    return false;
  }
  uint8_t checksum = 0;
  for (size_t i = 1; i < star; i++) {
    checksum ^= (uint8_t)gga[i];
  }
  return strtol(gga.substr(star + 1, 2).c_str(), NULL, 16) == checksum;
}

// Split a sentence into comma-separated fields (checksum stripped)
std::vector<std::string> ggaFields(const std::string &gga) {
  std::vector<std::string> fields;
  const std::string body = gga.substr(1, gga.find('*') - 1);
  std::stringstream ss(body);
  std::string field;
  while (std::getline(ss, field, ',')) {
    fields.push_back(field);
  }
  if (!body.empty() && body[body.size() - 1] == ',') {
    fields.push_back("");
  }
  return fields;
}

std::string gga(double lat, double lon, double alt, double t) {
  std::string out;
  generateGGAString(lat, lon, alt, t, out);
  return out;
}

} // namespace

/*********************************************************************
 * Configuration checks
 *********************************************************************/

TEST(Config, portBoundaries)
{
  EXPECT_TRUE(isValidPort(0));
  EXPECT_TRUE(isValidPort(1));
  EXPECT_TRUE(isValidPort(3000));
  EXPECT_TRUE(isValidPort(65534));
  EXPECT_TRUE(isValidPort(65535));
  EXPECT_FALSE(isValidPort(-1));
  EXPECT_FALSE(isValidPort(65536));
  EXPECT_FALSE(isValidPort(INT_MIN));
  EXPECT_FALSE(isValidPort(INT_MAX));
}

TEST(Config, ipAddress)
{
  // Empty means "all interfaces"
  EXPECT_TRUE(isValidIpAddress(""));

  EXPECT_TRUE(isValidIpAddress("127.0.0.1"));
  EXPECT_TRUE(isValidIpAddress("195.0.0.20"));
  EXPECT_TRUE(isValidIpAddress("0.0.0.0"));
  EXPECT_TRUE(isValidIpAddress("255.255.255.255"));

  // inet_aton would accept these short forms as different addresses
  EXPECT_FALSE(isValidIpAddress("192.168.1"));
  EXPECT_FALSE(isValidIpAddress("10.1"));
  EXPECT_FALSE(isValidIpAddress("3232235777"));
  EXPECT_FALSE(isValidIpAddress("0x7f.0.0.1"));

  // Out of range or malformed
  EXPECT_FALSE(isValidIpAddress("256.0.0.1"));
  EXPECT_FALSE(isValidIpAddress("1.2.3.256"));
  EXPECT_FALSE(isValidIpAddress("1.2.3.4.5"));
  EXPECT_FALSE(isValidIpAddress("1.2.3."));
  EXPECT_FALSE(isValidIpAddress("-1.2.3.4"));
  EXPECT_FALSE(isValidIpAddress(" 1.2.3.4"));
  EXPECT_FALSE(isValidIpAddress("1.2.3.4 "));
  EXPECT_FALSE(isValidIpAddress("localhost"));
  EXPECT_FALSE(isValidIpAddress("::1"));
  EXPECT_FALSE(isValidIpAddress(std::string("1.2.3.4\0junk", 12)));
}

/*********************************************************************
 * SocketFd
 *********************************************************************/

TEST(SocketFd, closesOnDestructionAndReset)
{
  int raw = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  ASSERT_GE(raw, 0);
  {
    SocketFd fd(raw);
    EXPECT_EQ(raw, fd.get());
    EXPECT_TRUE(fdIsOpen(raw));
  }
  EXPECT_FALSE(fdIsOpen(raw));

  int a = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  int b = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  ASSERT_GE(a, 0);
  ASSERT_GE(b, 0);
  SocketFd fd(a);
  fd.reset(b);
  EXPECT_FALSE(fdIsOpen(a));
  EXPECT_TRUE(fdIsOpen(b));
  EXPECT_EQ(b, fd.get());
  fd.reset();
  EXPECT_FALSE(fdIsOpen(b));
  EXPECT_EQ(-1, fd.get());

  // Resetting an empty owner, or to -1 (a failed openSocket), is a no-op
  fd.reset(-1);
  fd.reset();
  EXPECT_EQ(-1, fd.get());
}

/*********************************************************************
 * openSocket
 *********************************************************************/

TEST(OpenSocket, bindsLoopbackAndAny)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  EXPECT_NE(0, boundPort(fd.get()));

  SocketFd any(openSocket("", "", 0));
  ASSERT_GE(any.get(), 0);
}

TEST(OpenSocket, invalidAddressFailsWithoutLeak)
{
  const int before = countOpenFds();
  EXPECT_EQ(-1, openSocket("", "192.168.1", 0));
  EXPECT_EQ(-1, openSocket("", "256.0.0.1", 0));
  EXPECT_EQ(-1, openSocket("", "not an ip", 0));
  EXPECT_EQ(before, countOpenFds());
}

TEST(OpenSocket, nonLocalAddressFailsWithoutLeak)
{
  // TEST-NET-1 is never assigned to a local interface: bind() fails with EADDRNOTAVAIL
  const int before = countOpenFds();
  EXPECT_EQ(-1, openSocket("", "192.0.2.1", 0));
  EXPECT_EQ(before, countOpenFds());
}

TEST(OpenSocket, missingInterfaceFailsWithoutLeak)
{
  // Fails with ENODEV (or EPERM without CAP_NET_RAW); either way it must fail cleanly
  const int before = countOpenFds();
  EXPECT_EQ(-1, openSocket("nonexistent0", "", 0));
  EXPECT_EQ(before, countOpenFds());
}

TEST(OpenSocket, portInUseFailsWithoutLeak)
{
  // A socket without SO_REUSEADDR holds the port exclusively
  int holder = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  ASSERT_GE(holder, 0);
  SocketFd holder_fd(holder);
  sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = 0;
  inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
  ASSERT_EQ(0, bind(holder, (sockaddr*)&addr, sizeof(addr)));
  const uint16_t port = boundPort(holder);
  ASSERT_NE(0, port);

  const int before = countOpenFds();
  EXPECT_EQ(-1, openSocket("", "127.0.0.1", port));
  EXPECT_EQ(before, countOpenFds());

  // Once the holder is gone the same port binds (the node's retry loop relies on this)
  holder_fd.reset();
  SocketFd fd(openSocket("", "127.0.0.1", port));
  EXPECT_GE(fd.get(), 0);
}

TEST(OpenSocket, reuseAddrAllowsOverlappingRestart)
{
  // Old and new node instances both set SO_REUSEADDR, so the new one can bind
  // while the old one is still shutting down
  SocketFd first(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(first.get(), 0);
  const uint16_t port = boundPort(first.get());
  SocketFd second(openSocket("", "127.0.0.1", port));
  EXPECT_GE(second.get(), 0);
}

/*********************************************************************
 * readSocket
 *********************************************************************/

TEST(ReadSocket, invalidFd)
{
  Packet packet;
  EXPECT_EQ(-1, readSocket(-1, 10, &packet, sizeof(packet)));
  EXPECT_EQ(-1, readSocket(INT_MIN, 10, &packet, sizeof(packet)));
}

TEST(ReadSocket, closedFdIsError)
{
  // poll() reports POLLNVAL for a closed descriptor
  int raw = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  ASSERT_GE(raw, 0);
  close(raw);
  Packet packet;
  EXPECT_EQ(-1, readSocket(raw, 10, &packet, sizeof(packet)));
}

TEST(ReadSocket, timeout)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  Packet packet;

  const double start = wallSec();
  EXPECT_EQ(0, readSocket(fd.get(), 50, &packet, sizeof(packet)));
  const double elapsed = wallSec() - start;
  EXPECT_GE(elapsed, 0.045);
  EXPECT_LT(elapsed, 1.0);

  // Zero timeout returns immediately
  EXPECT_EQ(0, readSocket(fd.get(), 0, &packet, sizeof(packet)));
}

TEST(ReadSocket, exactPacketAndSource)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  const uint16_t port = boundPort(fd.get());

  Packet sent;
  memset(&sent, 0xA5, sizeof(sent));
  ASSERT_TRUE(sendTo(port, &sent, sizeof(sent)));

  Packet received;
  memset(&received, 0, sizeof(received));
  sockaddr source;
  memset(&source, 0, sizeof(source));
  EXPECT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &received, sizeof(received), &source));
  EXPECT_EQ(0, memcmp(&sent, &received, sizeof(Packet)));
  EXPECT_EQ(AF_INET, ((sockaddr_in*)&source)->sin_family);
  char ip[INET_ADDRSTRLEN];
  inet_ntop(AF_INET, &((sockaddr_in*)&source)->sin_addr, ip, sizeof(ip));
  EXPECT_STREQ("127.0.0.1", ip);
  EXPECT_NE(0, ntohs(((sockaddr_in*)&source)->sin_port));

  // Nothing left: next read times out
  EXPECT_EQ(0, readSocket(fd.get(), 10, &received, sizeof(received)));
}

TEST(ReadSocket, datagramSizeBoundaries)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  const uint16_t port = boundPort(fd.get());
  uint8_t out[256];
  memset(out, 0x11, sizeof(out));
  Packet packet;

  // 71, 72 and 73 bytes, plus empty and much larger datagrams. The node only
  // accepts an exact sizeof(Packet), so every other length must be reported as-is
  const size_t sizes[] = {0, 1, sizeof(Packet) - 1, sizeof(Packet), sizeof(Packet) + 1, 200};
  for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
    ASSERT_TRUE(sendTo(port, out, sizes[i])) << "size " << sizes[i];
    memset(&packet, 0, sizeof(packet));
    const int n = readSocket(fd.get(), 1000, &packet, sizeof(packet));
    EXPECT_EQ((int)sizes[i], n) << "size " << sizes[i];
    if (sizes[i] >= sizeof(Packet)) {
      // Never writes past the buffer, even for oversized datagrams
      EXPECT_EQ(0, memcmp(out, &packet, sizeof(Packet)));
    }
  }
}

TEST(ReadSocket, burstIsReadInOrder)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  const uint16_t port = boundPort(fd.get());

  const int N = 100; // Well inside the default socket buffer
  for (int i = 0; i < N; i++) {
    Packet p;
    memset(&p, 0, sizeof(p));
    p.time = (uint16_t)i;
    ASSERT_TRUE(sendTo(port, &p, sizeof(p)));
  }
  for (int i = 0; i < N; i++) {
    Packet p;
    ASSERT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p)));
    const int time = p.time; // Copy: packed fields can't be bound to a reference
    EXPECT_EQ(i, time);
  }
  Packet p;
  EXPECT_EQ(0, readSocket(fd.get(), 10, &p, sizeof(p)));
}

/*********************************************************************
 * Time and UTM helpers
 *********************************************************************/

TEST(Time, toUtcTime)
{
  // GPS epoch, minus the leap seconds
  EXPECT_DOUBLE_EQ(315964800.0 - 18.0, toUtcTime(0, 0));

  // 2026-01-01T00:00:00Z = Unix 1767225600 = GPS 1451260818 s = 24187680 min + 18000 ms
  EXPECT_DOUBLE_EQ(1767225600.0, toUtcTime(24187680, 18000));

  // Millisecond boundaries
  EXPECT_DOUBLE_EQ(toUtcTime(1000, 0) + 59.999, toUtcTime(1000, 59999));
  EXPECT_DOUBLE_EQ(toUtcTime(1001, 0), toUtcTime(1000, 60000));

  // Largest field values do not overflow
  EXPECT_DOUBLE_EQ(315964800.0 - 18.0 + 60.0 * 4294967295.0 + 65.535, toUtcTime(UINT32_MAX, UINT16_MAX));
}

TEST(Utm, zoneMeridian)
{
  EXPECT_DOUBLE_EQ(-177.0, getZoneMeridian("1N"));
  EXPECT_DOUBLE_EQ(-177.0, getZoneMeridian("01N"));
  EXPECT_DOUBLE_EQ(3.0, getZoneMeridian("31U"));
  EXPECT_DOUBLE_EQ(-81.0, getZoneMeridian("17T"));
  EXPECT_DOUBLE_EQ(177.0, getZoneMeridian("60X"));

  // Unparseable zone falls back to 0
  EXPECT_DOUBLE_EQ(0.0, getZoneMeridian(""));
  EXPECT_DOUBLE_EQ(0.0, getZoneMeridian("Z"));
  EXPECT_DOUBLE_EQ(0.0, getZoneMeridian("0"));
}

TEST(Utm, convergenceAngle)
{
  const double d2r = M_PI / 180.0;

  // Zero on the central meridian and on the equator
  EXPECT_DOUBLE_EQ(0.0, convergenceAngle(45 * d2r, 3 * d2r, 3 * d2r));
  EXPECT_DOUBLE_EQ(0.0, convergenceAngle(0.0, 6 * d2r, 3 * d2r));

  // East of the central meridian in the north: positive; mirrored is negative
  const double g = convergenceAngle(45 * d2r, 6 * d2r, 3 * d2r);
  EXPECT_GT(g, 0.0);
  EXPECT_DOUBLE_EQ(-g, convergenceAngle(45 * d2r, 0 * d2r, 3 * d2r));
  EXPECT_DOUBLE_EQ(-g, convergenceAngle(-45 * d2r, 6 * d2r, 3 * d2r));

  // Small-angle approximation: dlon * sin(lat)
  EXPECT_NEAR(3 * d2r * sin(45 * d2r), g, 1e-4);

  // At the pole it equals the longitude offset
  EXPECT_NEAR(3 * d2r, convergenceAngle(M_PI_2, 6 * d2r, 3 * d2r), 1e-12);
}

/*********************************************************************
 * Position validation
 *********************************************************************/

TEST(Position, validRange)
{
  EXPECT_TRUE(isPositionValid(0.0, 0.0, 0.0));
  EXPECT_TRUE(isPositionValid(0.9, 2.0, 123.4));
  EXPECT_TRUE(isPositionValid(-0.9, -2.0, -50.0));

  // Exact limits are accepted
  EXPECT_TRUE(isPositionValid(M_PI_2, 0.0, 0.0));
  EXPECT_TRUE(isPositionValid(-M_PI_2, 0.0, 0.0));
  EXPECT_TRUE(isPositionValid(0.0, M_PI, 0.0));
  EXPECT_TRUE(isPositionValid(0.0, -M_PI, 0.0));
  EXPECT_TRUE(isPositionValid(M_PI_2, M_PI, 0.0));

  // Altitude is only required to be finite
  EXPECT_TRUE(isPositionValid(0.0, 0.0, DBL_MAX));
  EXPECT_TRUE(isPositionValid(0.0, 0.0, -DBL_MAX));
  EXPECT_TRUE(isPositionValid(0.0, 0.0, DBL_MIN));
  EXPECT_TRUE(isPositionValid(-0.0, -0.0, -0.0));
}

TEST(Position, justOutsideRange)
{
  EXPECT_FALSE(isPositionValid(nextafter(M_PI_2, 10.0), 0.0, 0.0));
  EXPECT_FALSE(isPositionValid(nextafter(-M_PI_2, -10.0), 0.0, 0.0));
  EXPECT_FALSE(isPositionValid(0.0, nextafter(M_PI, 10.0), 0.0));
  EXPECT_FALSE(isPositionValid(0.0, nextafter(-M_PI, -10.0), 0.0));
  EXPECT_FALSE(isPositionValid(DBL_MAX, 0.0, 0.0));
  EXPECT_FALSE(isPositionValid(0.0, -DBL_MAX, 0.0));

  // Degrees passed by mistake
  EXPECT_FALSE(isPositionValid(45.0, 7.0, 0.0));
}

TEST(Position, nonFinite)
{
  const double bad[] = {NaN, -NaN, Inf, -Inf};
  for (size_t i = 0; i < 4; i++) {
    EXPECT_FALSE(isPositionValid(bad[i], 0.0, 0.0)) << i;
    EXPECT_FALSE(isPositionValid(0.0, bad[i], 0.0)) << i;
    EXPECT_FALSE(isPositionValid(0.0, 0.0, bad[i])) << i;
  }
}

/*********************************************************************
 * Covariance rotation
 *********************************************************************/

TEST(Covariance, identityAndHalfTurn)
{
  const double angles[] = {0.0, M_PI, -M_PI, 2 * M_PI};
  for (size_t i = 0; i < 4; i++) {
    const Covariance2D c = rotateDiagCovariance(0.04, 0.01, angles[i]);
    EXPECT_NEAR(0.04, c.xx, 1e-15) << angles[i];
    EXPECT_NEAR(0.01, c.yy, 1e-15) << angles[i];
    EXPECT_NEAR(0.0, c.xy, 1e-15) << angles[i];
  }
}

TEST(Covariance, quarterTurnSwapsAxes)
{
  const double angles[] = {M_PI_2, -M_PI_2, 3 * M_PI_2};
  for (size_t i = 0; i < 3; i++) {
    const Covariance2D c = rotateDiagCovariance(0.04, 0.01, angles[i]);
    EXPECT_NEAR(0.01, c.xx, 1e-15) << angles[i];
    EXPECT_NEAR(0.04, c.yy, 1e-15) << angles[i];
    EXPECT_NEAR(0.0, c.xy, 1e-15) << angles[i];
  }
}

TEST(Covariance, isotropicIsInvariant)
{
  // The case the old stddev-vector method got wrong: at 45 deg it published 0.02 / 0.00
  for (double a = -2 * M_PI; a <= 2 * M_PI; a += M_PI / 12) {
    const Covariance2D c = rotateDiagCovariance(0.01, 0.01, a);
    EXPECT_NEAR(0.01, c.xx, 1e-15) << a;
    EXPECT_NEAR(0.01, c.yy, 1e-15) << a;
    EXPECT_NEAR(0.0, c.xy, 1e-15) << a;
  }
}

TEST(Covariance, fortyFiveDegrees)
{
  // diag(4, 1) at 45 deg: xx = yy = 2.5, xy = 1.5; the sign of xy follows the angle
  Covariance2D c = rotateDiagCovariance(4.0, 1.0, M_PI_4);
  EXPECT_NEAR(2.5, c.xx, 1e-14);
  EXPECT_NEAR(2.5, c.yy, 1e-14);
  EXPECT_NEAR(1.5, c.xy, 1e-14);
  c = rotateDiagCovariance(4.0, 1.0, -M_PI_4);
  EXPECT_NEAR(2.5, c.xx, 1e-14);
  EXPECT_NEAR(2.5, c.yy, 1e-14);
  EXPECT_NEAR(-1.5, c.xy, 1e-14);
}

TEST(Covariance, zeroAndDegenerate)
{
  Covariance2D c = rotateDiagCovariance(0.0, 0.0, 1.234);
  EXPECT_EQ(0.0, c.xx);
  EXPECT_EQ(0.0, c.yy);
  EXPECT_EQ(0.0, c.xy);

  // One axis perfectly known: rank-1 result, still PSD with determinant 0
  c = rotateDiagCovariance(1.0, 0.0, 0.3);
  EXPECT_NEAR(cos(0.3) * cos(0.3), c.xx, 1e-15);
  EXPECT_NEAR(sin(0.3) * sin(0.3), c.yy, 1e-15);
  EXPECT_NEAR(c.xx * c.yy, c.xy * c.xy, 1e-15);
}

TEST(Covariance, invariantsAcrossAngles)
{
  // Rotation preserves trace and determinant and keeps the matrix PSD.
  // Variances span the NCOM range: 1 mm (1e-6 m^2) to 65.535 m (~4295 m^2).
  const double vars[][2] = {{1e-6, 1e-6}, {1e-6, 4294.8}, {4294.8, 1e-6}, {0.0153, 1.5239}, {2.0, 2.0}};
  for (size_t v = 0; v < sizeof(vars) / sizeof(vars[0]); v++) {
    const double vx = vars[v][0];
    const double vy = vars[v][1];
    for (int k = -720; k <= 720; k += 7) {
      const double a = k * M_PI / 180.0;
      const Covariance2D c = rotateDiagCovariance(vx, vy, a);
      const double scale = std::max(vx, vy);
      EXPECT_NEAR(vx + vy, c.xx + c.yy, 1e-12 * scale) << v << " " << k;
      EXPECT_NEAR(vx * vy, c.xx * c.yy - c.xy * c.xy, 1e-9 * scale * scale) << v << " " << k;
      EXPECT_GE(c.xx, 0.0);
      EXPECT_GE(c.yy, 0.0);
      EXPECT_LE(c.xy * c.xy, c.xx * c.yy * (1 + 1e-12) + 1e-24);
      EXPECT_GE(c.xx, std::min(vx, vy) * (1 - 1e-12));
      EXPECT_LE(c.xx, std::max(vx, vy) * (1 + 1e-12));
    }
  }
}

TEST(Covariance, matchesRotatedVectorTransform)
{
  // Same rotation the node applies to the vectors: x' = x cos a - y sin a, y' = x sin a + y cos a.
  // Push samples through it and compare the sample covariance to the analytic result.
  std::mt19937 rng(12345);
  const double sx = 0.3;
  const double sy = 0.05;
  std::normal_distribution<double> nx(0.0, sx);
  std::normal_distribution<double> ny(0.0, sy);
  const double angles[] = {0.0, 0.4, M_PI_4, 1.2, -2.5};
  const int N = 200000;
  for (size_t i = 0; i < sizeof(angles) / sizeof(angles[0]); i++) {
    const double a = angles[i];
    double sxx = 0, syy = 0, sxy = 0;
    for (int n = 0; n < N; n++) {
      const double x = nx(rng);
      const double y = ny(rng);
      const double xr = x * cos(a) - y * sin(a);
      const double yr = x * sin(a) + y * cos(a);
      sxx += xr * xr;
      syy += yr * yr;
      sxy += xr * yr;
    }
    const Covariance2D c = rotateDiagCovariance(sx * sx, sy * sy, a);
    // Standard error of a variance estimate is about var * sqrt(2/N) (~0.3%); allow 2%
    const double tol = 0.02 * sx * sx;
    EXPECT_NEAR(c.xx, sxx / N, tol) << a;
    EXPECT_NEAR(c.yy, syy / N, tol) << a;
    EXPECT_NEAR(c.xy, sxy / N, tol) << a;
  }
}

/*********************************************************************
 * GGA sentence
 *********************************************************************/

TEST(Gga, referenceSentence)
{
  // 48 deg 07.038' N, 11 deg 31.000' E, 545.4 m, 12:35:19 UTC
  const double t = 1767225600.0 + 12 * 3600 + 35 * 60 + 19;
  const std::string s = gga(48 + 7.038 / 60, 11 + 31.0 / 60, 545.4, t);
  EXPECT_EQ(0u, s.find("$GPGGA,123519,4807.038,N,01131.000,E,1,4,1.5,545.4,M,0,M,,*"));
  EXPECT_TRUE(ggaChecksumValid(s));
  ASSERT_GE(s.size(), 2u);
  EXPECT_EQ("\r\n", s.substr(s.size() - 2));
  EXPECT_EQ(s.size() - 1, s.find('\n'));
}

TEST(Gga, hemispheres)
{
  std::vector<std::string> f = ggaFields(gga(-33.5, -70.25, 10.0, 0.0));
  ASSERT_GE(f.size(), 6u);
  EXPECT_EQ("3330.000", f[2]);
  EXPECT_EQ("S", f[3]);
  EXPECT_EQ("07015.000", f[4]);
  EXPECT_EQ("W", f[5]);

  f = ggaFields(gga(33.5, 70.25, 10.0, 0.0));
  EXPECT_EQ("N", f[3]);
  EXPECT_EQ("E", f[5]);
}

TEST(Gga, coordinateBoundaries)
{
  std::vector<std::string> f = ggaFields(gga(90.0, 180.0, 0.0, 0.0));
  EXPECT_EQ("9000.000", f[2]);
  EXPECT_EQ("N", f[3]);
  EXPECT_EQ("18000.000", f[4]);
  EXPECT_EQ("E", f[5]);

  f = ggaFields(gga(-90.0, -180.0, 0.0, 0.0));
  EXPECT_EQ("9000.000", f[2]);
  EXPECT_EQ("S", f[3]);
  EXPECT_EQ("18000.000", f[4]);
  EXPECT_EQ("W", f[5]);

  f = ggaFields(gga(0.0, 0.0, 0.0, 0.0));
  EXPECT_EQ("0000.000", f[2]);
  EXPECT_EQ("00000.000", f[4]);
}

TEST(Gga, minuteRoundingCarriesIntoDegrees)
{
  // Just below a whole degree must not print "dd60.000"
  const double eps[] = {1e-9, 1e-7, 4e-6, 8.3e-6};
  for (size_t i = 0; i < 4; i++) {
    std::vector<std::string> f = ggaFields(gga(45.0 - eps[i], -(122.0 - eps[i]), 0.0, 0.0));
    EXPECT_EQ("4500.000", f[2]) << eps[i];
    EXPECT_EQ("12200.000", f[4]) << eps[i];
  }

  // Half-way point of the last digit, and just below it
  std::vector<std::string> f = ggaFields(gga(10.0 + 0.0015 / 60, 0.0, 0.0, 0.0));
  EXPECT_EQ("1000.002", f[2]);
  f = ggaFields(gga(10.0 + 0.0014 / 60, 0.0, 0.0, 0.0));
  EXPECT_EQ("1000.001", f[2]);

  // Never "60.000" anywhere in a sweep across a degree boundary
  for (int k = -2000; k <= 2000; k++) {
    const double lat = 37.0 + k * 1e-7;
    f = ggaFields(gga(lat, lat, 0.0, 0.0));
    EXPECT_EQ(std::string::npos, f[2].find("60.000")) << lat;
    EXPECT_EQ(std::string::npos, f[4].find("60.000")) << lat;
    EXPECT_EQ(8u, f[2].size());
    EXPECT_EQ(9u, f[4].size());
  }
}

TEST(Gga, timeOfDay)
{
  const double day = 1767225600.0; // Midnight UTC

  EXPECT_EQ("000000", ggaFields(gga(1, 1, 0, day))[1]);
  EXPECT_EQ("000001", ggaFields(gga(1, 1, 0, day + 1))[1]);
  EXPECT_EQ("235959", ggaFields(gga(1, 1, 0, day + 86399))[1]);
  EXPECT_EQ("000000", ggaFields(gga(1, 1, 0, day + 86400))[1]);
  EXPECT_EQ("120000", ggaFields(gga(1, 1, 0, day + 43200))[1]);

  // Fractions truncate to the current second; within 0.5 ms of the next second rounds up
  EXPECT_EQ("235959", ggaFields(gga(1, 1, 0, day + 86399.998))[1]);
  EXPECT_EQ("000000", ggaFields(gga(1, 1, 0, day + 86399.9996))[1]);
  EXPECT_EQ("000010", ggaFields(gga(1, 1, 0, day + 10.4))[1]);

  // No GPS time received yet
  EXPECT_EQ("000000", ggaFields(gga(1, 1, 0, 0.0))[1]);
}

TEST(Gga, everyExactSecondOfADay)
{
  // The old float code was one second early for 43,008 of these
  const double day = 1767225600.0;
  char expected[16];
  for (int s = 0; s < 86400; s++) {
    snprintf(expected, sizeof(expected), "%02d%02d%02d", s / 3600, (s / 60) % 60, s % 60);
    const std::vector<std::string> f = ggaFields(gga(1, 1, 0, day + s));
    if (f[1] != expected) {
      ADD_FAILURE() << "second " << s << ": got " << f[1] << ", expected " << expected;
      break;
    }
  }
}

TEST(Gga, altitude)
{
  EXPECT_EQ("545.4", ggaFields(gga(1, 1, 545.44, 0))[9]);
  EXPECT_EQ("545.5", ggaFields(gga(1, 1, 545.46, 0))[9]);
  EXPECT_EQ("00.0", ggaFields(gga(1, 1, 0.0, 0))[9]);
  EXPECT_EQ("-12.3", ggaFields(gga(1, 1, -12.3, 0))[9]);
  EXPECT_EQ("8848.9", ggaFields(gga(1, 1, 8848.86, 0))[9]);
  EXPECT_EQ("M", ggaFields(gga(1, 1, 0, 0))[10]);
}

TEST(Gga, fieldLayoutAndChecksum)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> lat(-90.0, 90.0);
  std::uniform_real_distribution<double> lon(-180.0, 180.0);
  std::uniform_real_distribution<double> alt(-500.0, 9000.0);
  std::uniform_real_distribution<double> t(0.0, 2e9);
  for (int i = 0; i < 2000; i++) {
    const std::string s = gga(lat(rng), lon(rng), alt(rng), t(rng));
    ASSERT_TRUE(ggaChecksumValid(s)) << s;
    const std::vector<std::string> f = ggaFields(s);
    ASSERT_EQ(15u, f.size()) << s;
    EXPECT_EQ("GPGGA", f[0]);
    EXPECT_EQ(6u, f[1].size()) << s;
    EXPECT_EQ(8u, f[2].size()) << s;
    EXPECT_EQ(9u, f[4].size()) << s;
    EXPECT_EQ("1", f[6]);
    EXPECT_EQ("4", f[7]);
    EXPECT_EQ("1.5", f[8]);
    // Minutes field < 60
    EXPECT_LT(atof(f[2].substr(2).c_str()), 60.0) << s;
    EXPECT_LT(atof(f[4].substr(3).c_str()), 60.0) << s;
  }
}

TEST(Gga, roundTripPrecision)
{
  std::mt19937 rng(99);
  std::uniform_real_distribution<double> lat(-90.0, 90.0);
  std::uniform_real_distribution<double> lon(-180.0, 180.0);
  for (int i = 0; i < 2000; i++) {
    const double la = lat(rng);
    const double lo = lon(rng);
    const std::vector<std::string> f = ggaFields(gga(la, lo, 0, 0));
    double la2 = atoi(f[2].substr(0, 2).c_str()) + atof(f[2].substr(2).c_str()) / 60.0;
    double lo2 = atoi(f[4].substr(0, 3).c_str()) + atof(f[4].substr(3).c_str()) / 60.0;
    if (f[3] == "S") la2 = -la2;
    if (f[5] == "W") lo2 = -lo2;
    EXPECT_NEAR(la, la2, 0.0005 / 60.0 + 1e-12) << la;
    EXPECT_NEAR(lo, lo2, 0.0005 / 60.0 + 1e-12) << lo;
  }
}

/*********************************************************************
 * Functional: binding and addressing
 *********************************************************************/

namespace {

// Send from an optional bound source address; returns sendto() errno (0 on success)
int sendFrom(const char *src_ip, uint16_t src_port, const char *dst_ip, uint16_t dst_port, const void *data, size_t size,
             uint16_t *actual_src_port = NULL) {
  int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd < 0) {
    return errno;
  }
  SocketFd owner(fd);
  if (src_ip) {
    sockaddr_in src;
    memset(&src, 0, sizeof(src));
    src.sin_family = AF_INET;
    src.sin_port = htons(src_port);
    inet_pton(AF_INET, src_ip, &src.sin_addr);
    if (bind(fd, (sockaddr*)&src, sizeof(src)) != 0) {
      return errno;
    }
  }
  sockaddr_in dst;
  memset(&dst, 0, sizeof(dst));
  dst.sin_family = AF_INET;
  dst.sin_port = htons(dst_port);
  inet_pton(AF_INET, dst_ip, &dst.sin_addr);
  if (sendto(fd, data, size, 0, (sockaddr*)&dst, sizeof(dst)) != (ssize_t)size) {
    return errno;
  }
  if (actual_src_port) {
    *actual_src_port = boundPort(fd);
  }
  return 0;
}

// A port with nothing listening on it (bound once, then released)
uint16_t closedPort() {
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  return boundPort(fd.get());
}

} // namespace

TEST(Functional, anyAddressReceivesOnLoopback)
{
  // ip_address unset: the node listens on every local address
  SocketFd fd(openSocket("", "", 0));
  ASSERT_GE(fd.get(), 0);
  const uint16_t port = boundPort(fd.get());
  Packet p;
  memset(&p, 0x5A, sizeof(p));
  ASSERT_EQ(0, sendFrom(NULL, 0, "127.0.0.1", port, &p, sizeof(p)));
  ASSERT_EQ(0, sendFrom(NULL, 0, "127.0.0.2", port, &p, sizeof(p)));
  EXPECT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p)));
  EXPECT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p)));
}

TEST(Functional, boundAddressFiltersDestination)
{
  // ip_address set: datagrams for other local addresses on the same port are not received
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  const uint16_t port = boundPort(fd.get());
  Packet p;
  memset(&p, 0, sizeof(p));
  ASSERT_EQ(0, sendFrom(NULL, 0, "127.0.0.2", port, &p, sizeof(p)));
  EXPECT_EQ(0, readSocket(fd.get(), 100, &p, sizeof(p)));
  ASSERT_EQ(0, sendFrom(NULL, 0, "127.0.0.1", port, &p, sizeof(p)));
  EXPECT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p)));
}

TEST(Functional, sourceAddressAndPortFromRecvfrom)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  const uint16_t port = boundPort(fd.get());

  // Two different senders: the source reported for each datagram must be its own
  const char *senders[] = {"127.0.0.3", "127.0.0.4"};
  for (size_t i = 0; i < 2; i++) {
    Packet p;
    memset(&p, (int)i, sizeof(p));
    uint16_t src_port = 0;
    ASSERT_EQ(0, sendFrom(senders[i], 0, "127.0.0.1", port, &p, sizeof(p), &src_port));
    ASSERT_NE(0, src_port);

    sockaddr source;
    memset(&source, 0xFF, sizeof(source));
    ASSERT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p), &source));
    const sockaddr_in *sin = (const sockaddr_in*)&source;
    char ip[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &sin->sin_addr, ip, sizeof(ip));
    EXPECT_STREQ(senders[i], ip);
    EXPECT_EQ(src_port, ntohs(sin->sin_port));
    EXPECT_EQ(AF_INET, sin->sin_family);
  }
}

TEST(Functional, nullSourcePointerIsAllowed)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  Packet p;
  memset(&p, 0, sizeof(p));
  ASSERT_TRUE(sendTo(boundPort(fd.get()), &p, sizeof(p)));
  EXPECT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p), NULL));
}

/*********************************************************************
 * MTU and maximum UDP payload boundaries
 *********************************************************************/

TEST(Mtu, largeDatagramsReportFullSizeWithoutOverflow)
{
  // 1472 = Ethernet MTU payload, 1473 = first size that fragments, 65507 = IPv4 UDP maximum.
  // The node reads into a 72-byte Packet: the length must be reported in full (so the node
  // rejects it) and nothing may be written past the buffer.
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  int rcvbuf = 1 << 20;
  setsockopt(fd.get(), SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
  const uint16_t port = boundPort(fd.get());

  struct Guarded {
    Packet packet;
    uint8_t guard[4096];
  } buf;

  const size_t sizes[] = {1471, 1472, 1473, 9000, 65506, 65507};
  std::vector<uint8_t> payload(65507);
  for (size_t i = 0; i < payload.size(); i++) {
    payload[i] = (uint8_t)(i * 7 + 3);
  }
  for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
    ASSERT_EQ(0, sendFrom(NULL, 0, "127.0.0.1", port, payload.data(), sizes[i])) << sizes[i];
    memset(&buf, 0xCC, sizeof(buf));
    EXPECT_EQ((int)sizes[i], readSocket(fd.get(), 1000, &buf.packet, sizeof(buf.packet))) << sizes[i];
    EXPECT_EQ(0, memcmp(payload.data(), &buf.packet, sizeof(Packet))) << sizes[i];
    bool guard_intact = true;
    for (size_t g = 0; g < sizeof(buf.guard); g++) {
      guard_intact = guard_intact && buf.guard[g] == 0xCC;
    }
    EXPECT_TRUE(guard_intact) << sizes[i];
  }
}

TEST(Mtu, maximumPayloadIsReceivedIntact)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  int rcvbuf = 1 << 20;
  setsockopt(fd.get(), SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
  std::vector<uint8_t> out(65507), in(65507 + 16, 0);
  for (size_t i = 0; i < out.size(); i++) {
    out[i] = (uint8_t)(i ^ (i >> 8));
  }
  ASSERT_EQ(0, sendFrom(NULL, 0, "127.0.0.1", boundPort(fd.get()), out.data(), out.size()));
  ASSERT_EQ(65507, readSocket(fd.get(), 1000, in.data(), in.size()));
  EXPECT_EQ(0, memcmp(out.data(), in.data(), out.size()));
}

TEST(Mtu, aboveMaximumPayloadCannotBeSent)
{
  // 65508 bytes doesn't fit in an IPv4 datagram: the sender gets EMSGSIZE, so the
  // receiver never has to handle it
  std::vector<uint8_t> out(65508, 0);
  EXPECT_EQ(EMSGSIZE, sendFrom(NULL, 0, "127.0.0.1", closedPort(), out.data(), out.size()));
}

/*********************************************************************
 * Error handling and robustness on real sockets
 *********************************************************************/

namespace {
volatile sig_atomic_t g_alarms = 0;
void onAlarm(int) { g_alarms++; }
}

TEST(Robustness, signalDuringPollIsTreatedAsTimeout)
{
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);

  struct sigaction sa, old_sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = onAlarm;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0; // No SA_RESTART (poll is never restarted anyway)
  ASSERT_EQ(0, sigaction(SIGALRM, &sa, &old_sa));
  g_alarms = 0;
  itimerval timer;
  memset(&timer, 0, sizeof(timer));
  timer.it_value.tv_usec = 20000;
  ASSERT_EQ(0, setitimer(ITIMER_REAL, &timer, NULL));

  Packet p;
  const double start = wallSec();
  EXPECT_EQ(0, readSocket(fd.get(), 5000, &p, sizeof(p)));
  const double elapsed = wallSec() - start;
  EXPECT_EQ(1, (int)g_alarms);
  EXPECT_LT(elapsed, 1.0); // Returned at the signal, not after 5 s

  sigaction(SIGALRM, &old_sa, NULL);

  // Socket still usable after the interruption
  memset(&p, 0, sizeof(p));
  ASSERT_TRUE(sendTo(boundPort(fd.get()), &p, sizeof(p)));
  EXPECT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p)));
}

TEST(Robustness, nonBlockingSocketStillHonoursTimeout)
{
  // O_NONBLOCK on the fd must not turn readSocket into a busy return
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  ASSERT_EQ(0, fcntl(fd.get(), F_SETFL, fcntl(fd.get(), F_GETFL) | O_NONBLOCK));
  Packet p;
  const double start = wallSec();
  EXPECT_EQ(0, readSocket(fd.get(), 50, &p, sizeof(p)));
  EXPECT_GE(wallSec() - start, 0.045);

  memset(&p, 0, sizeof(p));
  ASSERT_TRUE(sendTo(boundPort(fd.get()), &p, sizeof(p)));
  EXPECT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p)));
  // Empty again: EAGAIN never surfaces as an error
  EXPECT_EQ(0, readSocket(fd.get(), 0, &p, sizeof(p)));
}

TEST(Robustness, receiveTimeoutOptionDoesNotOverridePollTimeout)
{
  // The timeout comes from poll(); SO_RCVTIMEO (set by someone else) must not shorten it
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  timeval tv;
  tv.tv_sec = 0;
  tv.tv_usec = 1000;
  ASSERT_EQ(0, setsockopt(fd.get(), SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)));
  Packet p;
  const double start = wallSec();
  EXPECT_EQ(0, readSocket(fd.get(), 80, &p, sizeof(p)));
  const double elapsed = wallSec() - start;
  EXPECT_GE(elapsed, 0.075);
  EXPECT_LT(elapsed, 1.0);
}

TEST(Robustness, icmpPortUnreachableIsIgnoredOnUnconnectedSocket)
{
  // The node's socket is never connected, so an ICMP port-unreachable caused by a datagram
  // it sent (it never does, but a shared socket might) must not surface as a read error
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  sockaddr_in dst;
  memset(&dst, 0, sizeof(dst));
  dst.sin_family = AF_INET;
  dst.sin_port = htons(closedPort());
  inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);
  const char ping[] = "x";
  ASSERT_EQ(1, sendto(fd.get(), ping, 1, 0, (sockaddr*)&dst, sizeof(dst)));
  usleep(20000);

  Packet p;
  EXPECT_EQ(0, readSocket(fd.get(), 50, &p, sizeof(p)));
  memset(&p, 0, sizeof(p));
  ASSERT_TRUE(sendTo(boundPort(fd.get()), &p, sizeof(p)));
  EXPECT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p)));
}

TEST(Robustness, pendingSocketErrorIsReportedOnceThenCleared)
{
  // A connected UDP socket does get ICMP errors (ECONNREFUSED). readSocket must report the
  // error once and clear it; otherwise poll() keeps returning POLLERR and the node's loop spins.
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  sockaddr_in dst;
  memset(&dst, 0, sizeof(dst));
  dst.sin_family = AF_INET;
  dst.sin_port = htons(closedPort());
  inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);
  ASSERT_EQ(0, connect(fd.get(), (sockaddr*)&dst, sizeof(dst)));
  const char ping[] = "x";
  ASSERT_EQ(1, send(fd.get(), ping, 1, 0));
  usleep(20000);

  Packet p;
  EXPECT_EQ(-1, readSocket(fd.get(), 50, &p, sizeof(p)));
  EXPECT_EQ(0, readSocket(fd.get(), 50, &p, sizeof(p)));
  EXPECT_EQ(0, readSocket(fd.get(), 50, &p, sizeof(p)));
}

/*********************************************************************
 * Delivery behaviour under duplication and reordering (socket level)
 *********************************************************************/

TEST(Delivery, duplicatesAndReorderedDatagramsArePassedThroughUnchanged)
{
  // readSocket does no deduplication or reordering of its own: what arrives is returned
  // one datagram per call, in arrival order
  SocketFd fd(openSocket("", "127.0.0.1", 0));
  ASSERT_GE(fd.get(), 0);
  const uint16_t port = boundPort(fd.get());
  const uint16_t order[] = {3, 1, 2, 2, 5, 4, 4, 4, 0};
  const size_t n = sizeof(order) / sizeof(order[0]);
  for (size_t i = 0; i < n; i++) {
    Packet p;
    memset(&p, 0, sizeof(p));
    p.time = order[i];
    ASSERT_TRUE(sendTo(port, &p, sizeof(p)));
  }
  for (size_t i = 0; i < n; i++) {
    Packet p;
    ASSERT_EQ((int)sizeof(Packet), readSocket(fd.get(), 1000, &p, sizeof(p)));
    const int time = p.time;
    EXPECT_EQ(order[i], time) << i;
  }
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  // The library logs with ROS_ERROR_THROTTLE, which reads ros::Time::now(); without
  // ros::init() (these tests need no master) the clock must be initialised here
  ros::Time::init();
  return RUN_ALL_TESTS();
}
