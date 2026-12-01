/*********************************************************************
 * Fault-injection test for readSocket() in ncom_utils.cpp.
 *
 * Linked with -Wl,--wrap=poll,--wrap=recvfrom (see tests/CMakeLists.txt), so
 * calls from the ncom_utils library go to the __wrap_ functions below. Each
 * test queues the results it wants; with nothing queued the real call runs.
 * This reaches error paths that a real socket can't be made to hit on demand.
 *********************************************************************/

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <poll.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include <deque>

// File under test
#include "../src/ncom_utils.h"

// ros::Time, for the throttled error logging in ncom_utils
#include <ros/time.h>

// Packet structure
#include "../src/dispatch.h"

namespace {

struct Fault {
  int ret;      // Return value
  int err;      // errno to set
  short revents; // poll() only: revents to report when ret > 0
};

std::deque<Fault> g_poll_faults;
std::deque<Fault> g_recv_faults;
int g_poll_calls = 0;
int g_recv_calls = 0;
int g_last_recv_flags = 0;
int g_last_poll_timeout = 0;

void resetFaults() {
  g_poll_faults.clear();
  g_recv_faults.clear();
  g_poll_calls = 0;
  g_recv_calls = 0;
  g_last_recv_flags = 0;
  g_last_poll_timeout = 0;
}

Fault pollReady(short revents = POLLIN) { Fault f = {1, 0, revents}; return f; }
Fault fail(int err) { Fault f = {-1, err, 0}; return f; }

} // namespace

extern "C" {
int __real_poll(struct pollfd *fds, nfds_t nfds, int timeout);
ssize_t __real_recvfrom(int fd, void *buf, size_t len, int flags, struct sockaddr *addr, socklen_t *addrlen);

int __wrap_poll(struct pollfd *fds, nfds_t nfds, int timeout)
{
  g_poll_calls++;
  g_last_poll_timeout = timeout;
  if (g_poll_faults.empty()) {
    return __real_poll(fds, nfds, timeout);
  }
  const Fault f = g_poll_faults.front();
  g_poll_faults.pop_front();
  if (f.ret > 0) {
    fds[0].revents = f.revents;
  }
  errno = f.err;
  return f.ret;
}

ssize_t __wrap_recvfrom(int fd, void *buf, size_t len, int flags, struct sockaddr *addr, socklen_t *addrlen)
{
  g_recv_calls++;
  g_last_recv_flags = flags;
  if (g_recv_faults.empty()) {
    return __real_recvfrom(fd, buf, len, flags, addr, addrlen);
  }
  const Fault f = g_recv_faults.front();
  g_recv_faults.pop_front();
  errno = f.err;
  return f.ret;
}

// With _FORTIFY_SOURCE (on by default in Ubuntu's optimised builds) glibc routes
// poll()/recvfrom() through these checked variants, so wrap them as well
int __real___poll_chk(struct pollfd *fds, nfds_t nfds, int timeout, size_t fdslen);
ssize_t __real___recvfrom_chk(int fd, void *buf, size_t len, size_t buflen, int flags,
                              struct sockaddr *addr, socklen_t *addrlen);

int __wrap___poll_chk(struct pollfd *fds, nfds_t nfds, int timeout, size_t fdslen)
{
  if (g_poll_faults.empty()) {
    g_poll_calls++;
    g_last_poll_timeout = timeout;
    return __real___poll_chk(fds, nfds, timeout, fdslen);
  }
  return __wrap_poll(fds, nfds, timeout);
}

ssize_t __wrap___recvfrom_chk(int fd, void *buf, size_t len, size_t buflen, int flags,
                              struct sockaddr *addr, socklen_t *addrlen)
{
  if (g_recv_faults.empty()) {
    g_recv_calls++;
    g_last_recv_flags = flags;
    return __real___recvfrom_chk(fd, buf, len, buflen, flags, addr, addrlen);
  }
  return __wrap_recvfrom(fd, buf, len, flags, addr, addrlen);
}
}

namespace {

class Socket {
public:
  Socket() : fd_(openSocket("", "127.0.0.1", 0)) {}
  int fd() const { return fd_.get(); }
  uint16_t port() const {
    sockaddr_in a;
    socklen_t len = sizeof(a);
    getsockname(fd_.get(), (sockaddr*)&a, &len);
    return ntohs(a.sin_port);
  }
  bool sendPacket() const {
    Packet p;
    memset(&p, 0x3C, sizeof(p));
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    SocketFd owner(s);
    sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons(port());
    inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);
    return sendto(s, &p, sizeof(p), 0, (sockaddr*)&dst, sizeof(dst)) == (ssize_t)sizeof(p);
  }
private:
  SocketFd fd_;
};

} // namespace

/*********************************************************************
 * poll() failures
 *********************************************************************/

TEST(PollFaults, interruptedIsTimeout)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  resetFaults();
  g_poll_faults.push_back(fail(EINTR));
  Packet p;
  EXPECT_EQ(0, readSocket(s.fd(), 10, &p, sizeof(p)));
  EXPECT_EQ(0, g_recv_calls);
}

TEST(PollFaults, hardErrorsAreReported)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  const int errs[] = {EINVAL, ENOMEM, EFAULT};
  for (size_t i = 0; i < 3; i++) {
    resetFaults();
    g_poll_faults.push_back(fail(errs[i]));
    Packet p;
    EXPECT_EQ(-1, readSocket(s.fd(), 10, &p, sizeof(p))) << errs[i];
    EXPECT_EQ(0, g_recv_calls) << errs[i];
  }
}

TEST(PollFaults, hangupAndInvalidAreReportedWithoutReading)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  const short revents[] = {POLLHUP, POLLNVAL, (short)(POLLIN | POLLHUP), (short)(POLLIN | POLLNVAL)};
  for (size_t i = 0; i < 4; i++) {
    resetFaults();
    g_poll_faults.push_back(pollReady(revents[i]));
    Packet p;
    EXPECT_EQ(-1, readSocket(s.fd(), 10, &p, sizeof(p))) << revents[i];
    EXPECT_EQ(0, g_recv_calls) << revents[i];
  }
}

TEST(PollFaults, errorTakesPriorityOverData)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  resetFaults();
  g_poll_faults.push_back(pollReady(POLLIN | POLLERR));
  Packet p;
  EXPECT_EQ(-1, readSocket(s.fd(), 10, &p, sizeof(p)));
  EXPECT_EQ(0, g_recv_calls);
}

TEST(PollFaults, spuriousWakeupWithoutPollinIsTimeout)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  resetFaults();
  g_poll_faults.push_back(pollReady(0));
  g_poll_faults.push_back(pollReady(POLLOUT));
  Packet p;
  EXPECT_EQ(0, readSocket(s.fd(), 10, &p, sizeof(p)));
  EXPECT_EQ(0, readSocket(s.fd(), 10, &p, sizeof(p)));
  EXPECT_EQ(0, g_recv_calls);
}

TEST(PollFaults, timeoutIsPassedThrough)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  resetFaults();
  Packet p;
  const unsigned int timeouts[] = {0, 1, 10, 1000};
  for (size_t i = 0; i < 4; i++) {
    g_poll_faults.push_back(Fault{0, 0, 0});
    EXPECT_EQ(0, readSocket(s.fd(), timeouts[i], &p, sizeof(p)));
    EXPECT_EQ((int)timeouts[i], g_last_poll_timeout);
  }
}

/*********************************************************************
 * recvfrom() failures after poll() reported data
 *********************************************************************/

TEST(RecvFaults, wouldBlockAndInterruptAreTimeouts)
{
  // e.g. another reader drained the datagram between poll() and recvfrom()
  Socket s;
  ASSERT_GE(s.fd(), 0);
  const int errs[] = {EAGAIN, EWOULDBLOCK, EINTR};
  for (size_t i = 0; i < 3; i++) {
    resetFaults();
    g_poll_faults.push_back(pollReady());
    g_recv_faults.push_back(fail(errs[i]));
    Packet p;
    EXPECT_EQ(0, readSocket(s.fd(), 10, &p, sizeof(p))) << errs[i];
    EXPECT_EQ(1, g_recv_calls) << errs[i];
  }
}

TEST(RecvFaults, hardErrorsAreReported)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  const int errs[] = {ECONNREFUSED, ENOMEM, EBADF, ENOTSOCK, EFAULT};
  for (size_t i = 0; i < 5; i++) {
    resetFaults();
    g_poll_faults.push_back(pollReady());
    g_recv_faults.push_back(fail(errs[i]));
    Packet p;
    EXPECT_EQ(-1, readSocket(s.fd(), 10, &p, sizeof(p))) << errs[i];
  }
}

TEST(RecvFaults, nonBlockingAndTruncationFlagsAreUsed)
{
  // MSG_DONTWAIT: never block after poll(); MSG_TRUNC: report the real datagram size
  Socket s;
  ASSERT_GE(s.fd(), 0);
  resetFaults();
  ASSERT_TRUE(s.sendPacket());
  Packet p;
  EXPECT_EQ((int)sizeof(Packet), readSocket(s.fd(), 1000, &p, sizeof(p)));
  EXPECT_EQ(1, g_recv_calls);
  EXPECT_TRUE(g_last_recv_flags & MSG_DONTWAIT);
  EXPECT_TRUE(g_last_recv_flags & MSG_TRUNC);
}

TEST(RecvFaults, shortAndOversizeLengthsArePassedThrough)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  const int lengths[] = {0, 1, 71, 72, 73, 65507};
  for (size_t i = 0; i < 6; i++) {
    resetFaults();
    g_poll_faults.push_back(pollReady());
    Fault f = {lengths[i], 0, 0};
    g_recv_faults.push_back(f);
    Packet p;
    EXPECT_EQ(lengths[i], readSocket(s.fd(), 10, &p, sizeof(p)));
  }
}

/*********************************************************************
 * Recovery: after any injected fault the next real datagram is read
 *********************************************************************/

TEST(Recovery, realDatagramAfterEveryFault)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  Packet p;

  resetFaults();
  g_poll_faults.push_back(fail(EINTR));
  g_poll_faults.push_back(fail(ENOMEM));
  g_poll_faults.push_back(pollReady(POLLHUP));
  g_poll_faults.push_back(pollReady());
  g_recv_faults.push_back(fail(EAGAIN));
  g_poll_faults.push_back(pollReady());
  g_recv_faults.push_back(fail(ECONNREFUSED));
  for (int i = 0; i < 5; i++) {
    readSocket(s.fd(), 10, &p, sizeof(p));
  }
  ASSERT_TRUE(g_poll_faults.empty());
  ASSERT_TRUE(g_recv_faults.empty());

  ASSERT_TRUE(s.sendPacket());
  memset(&p, 0, sizeof(p));
  EXPECT_EQ((int)sizeof(Packet), readSocket(s.fd(), 1000, &p, sizeof(p)));
  EXPECT_EQ(0x3C, ((uint8_t*)&p)[10]);
}

TEST(Recovery, interruptStormThenData)
{
  Socket s;
  ASSERT_GE(s.fd(), 0);
  resetFaults();
  for (int i = 0; i < 1000; i++) {
    g_poll_faults.push_back(fail(EINTR));
  }
  Packet p;
  for (int i = 0; i < 1000; i++) {
    ASSERT_EQ(0, readSocket(s.fd(), 10, &p, sizeof(p))) << i;
  }
  ASSERT_TRUE(s.sendPacket());
  EXPECT_EQ((int)sizeof(Packet), readSocket(s.fd(), 1000, &p, sizeof(p)));
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  // The library logs with ROS_ERROR_THROTTLE, which reads ros::Time::now(); without
  // ros::init() (these tests need no master) the clock must be initialised here
  ros::Time::init();
  return RUN_ALL_TESTS();
}
