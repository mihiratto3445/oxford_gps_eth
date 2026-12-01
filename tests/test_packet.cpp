/*********************************************************************
 * C++ unit test for dispatch.h
 *********************************************************************/

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <random>

// File under test
#include "../src/dispatch.h"

// Test verifying packet sync byte
TEST(PACKET, sync)
{
  // Test the validatePacket() function
  Packet packet;
  memset(&packet, 0x00, sizeof(packet));
  packet.sync = 0xE7 + 1;
  while (packet.sync != 0xE7) {
    ASSERT_FALSE(validatePacket(&packet));
    packet.sync++;
  }
  ASSERT_TRUE(validatePacket(&packet));
}

// Test verifying packet checksum
TEST(PACKET, chksum3)
{
  Packet packet;

  // Packet of all zero
  memset(&packet, 0x00, sizeof(packet));
  packet.sync = 0xE7;
  packet.chksum3 = 0x00;
  ASSERT_TRUE(validatePacket(&packet));
  packet.chksum3++;
  while (packet.chksum3 != 0x00) {
    ASSERT_FALSE(validatePacket(&packet));
    packet.chksum3++;
  }

  // Packet of all 13
  memset(&packet, 13, sizeof(packet));
  packet.sync = 0xE7;
  packet.chksum3 = (uint8_t)(13*70);
  ASSERT_TRUE(validatePacket(&packet));
  packet.chksum3++;
  while (packet.chksum3 != (uint8_t)(13*70)) {
    ASSERT_FALSE(validatePacket(&packet));
    packet.chksum3++;
  }

  // Packet of all 191
  memset(&packet, 191, sizeof(packet));
  packet.sync = 0xE7;
  packet.chksum3 = (uint8_t)(191*70);
  ASSERT_TRUE(validatePacket(&packet));
  packet.chksum3++;
  while (packet.chksum3 != (uint8_t)(191*70)) {
    ASSERT_FALSE(validatePacket(&packet));
    packet.chksum3++;
  }
}

// Make a packet valid: sync byte plus the whole-packet checksum (the one validatePacket checks)
static void sealPacket(Packet &packet)
{
  packet.sync = 0xE7;
  const uint8_t *ptr = (const uint8_t*)&packet;
  uint8_t chksum = 0;
  for (size_t i = 1; i < sizeof(Packet) - 1; i++) {
    chksum += ptr[i];
  }
  packet.chksum3 = chksum;
}

static Packet randomValidPacket(std::mt19937 &rng)
{
  Packet packet;
  uint8_t *bytes = (uint8_t*)&packet;
  for (size_t i = 0; i < sizeof(Packet); i++) {
    bytes[i] = (uint8_t)rng();
  }
  sealPacket(packet);
  return packet;
}

// Every single-bit error anywhere in the 72 bytes is caught
TEST(PACKET, singleBitFlipsAlwaysDetected)
{
  std::mt19937 rng(1);
  for (int n = 0; n < 50; n++) {
    const Packet good = randomValidPacket(rng);
    ASSERT_TRUE(validatePacket(&good));
    for (size_t byte = 0; byte < sizeof(Packet); byte++) {
      for (int bit = 0; bit < 8; bit++) {
        Packet bad = good;
        ((uint8_t*)&bad)[byte] ^= (uint8_t)(1u << bit);
        ASSERT_FALSE(validatePacket(&bad)) << "byte " << byte << " bit " << bit;
      }
    }
  }
}

// Any change to a single byte is caught
TEST(PACKET, singleByteCorruptionAlwaysDetected)
{
  std::mt19937 rng(2);
  for (int n = 0; n < 10; n++) {
    const Packet good = randomValidPacket(rng);
    for (size_t byte = 0; byte < sizeof(Packet); byte++) {
      for (int delta = 1; delta < 256; delta++) {
        Packet bad = good;
        ((uint8_t*)&bad)[byte] = (uint8_t)(((uint8_t*)&bad)[byte] + delta);
        ASSERT_FALSE(validatePacket(&bad)) << "byte " << byte << " delta " << delta;
      }
    }
  }
}

// Known limitation of the 8-bit additive checksum: changes that cancel out
// (here +d in one byte, -d in another) pass. This is why the node also range-checks
// the position before using it.
TEST(PACKET, compensatingCorruptionPasses)
{
  std::mt19937 rng(3);
  const Packet good = randomValidPacket(rng);
  Packet bad = good;
  uint8_t *bytes = (uint8_t*)&bad;
  // Top byte (sign + exponent) of the little-endian latitude and longitude doubles
  const size_t lat_top = offsetof(Packet, latitude) + 7;
  const size_t lon_top = offsetof(Packet, longitude) + 7;
  bytes[lat_top] = (uint8_t)(bytes[lat_top] + 0x40);
  bytes[lon_top] = (uint8_t)(bytes[lon_top] - 0x40);
  EXPECT_NE(0, memcmp(&good, &bad, sizeof(Packet)));
  EXPECT_TRUE(validatePacket(&bad));

  // Swapping two bytes is also invisible to an additive checksum
  bad = good;
  std::swap(((uint8_t*)&bad)[25], ((uint8_t*)&bad)[26]);
  if (((uint8_t*)&good)[25] != ((uint8_t*)&good)[26]) {
    EXPECT_NE(0, memcmp(&good, &bad, sizeof(Packet)));
  }
  EXPECT_TRUE(validatePacket(&bad));
}

// Random payloads with the right sync byte pass about 1 time in 256
TEST(PACKET, randomPayloadAcceptanceRate)
{
  std::mt19937 rng(4);
  const int N = 200000;
  int accepted = 0;
  for (int n = 0; n < N; n++) {
    Packet packet;
    uint8_t *bytes = (uint8_t*)&packet;
    for (size_t i = 0; i < sizeof(Packet); i++) {
      bytes[i] = (uint8_t)rng();
    }
    packet.sync = 0xE7;
    accepted += validatePacket(&packet) ? 1 : 0;
  }
  // Expected 781 +/- 28 (1 sigma); allow about 4.5 sigma
  EXPECT_GT(accepted, 650);
  EXPECT_LT(accepted, 910);
}

// Without the sync byte nothing passes, whatever the checksum
TEST(PACKET, wrongSyncNeverPasses)
{
  std::mt19937 rng(5);
  for (int n = 0; n < 20000; n++) {
    Packet packet = randomValidPacket(rng);
    packet.sync = (uint8_t)rng();
    if (packet.sync == 0xE7) {
      continue;
    }
    ASSERT_FALSE(validatePacket(&packet));
  }
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

