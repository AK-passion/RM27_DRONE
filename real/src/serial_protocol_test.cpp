// 中文导读（serial_protocol_test）：串口 v1/v2 帧编解码的可移植单元测试，不需要串口设备。
// 覆盖 v2 字段布局、sequence/时间戳、坏 CRC 重同步、跨字节块拆包以及 v1 兼容性。
#include "io/serial/protocol.hpp"
#include "tools/crc.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <vector>

namespace {

int failures = 0;

void check(bool condition, const char *message)
{
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

bool near(float actual, float expected)
{
  return std::fabs(actual - expected) <= 1e-5f;
}

std::uint16_t read_u16(const std::uint8_t *bytes)
{
  return static_cast<std::uint16_t>(bytes[0]) |
    static_cast<std::uint16_t>(static_cast<std::uint16_t>(bytes[1]) << 8);
}

std::uint32_t read_u32(const std::uint8_t *bytes)
{
  return static_cast<std::uint32_t>(bytes[0]) |
    (static_cast<std::uint32_t>(bytes[1]) << 8) |
    (static_cast<std::uint32_t>(bytes[2]) << 16) |
    (static_cast<std::uint32_t>(bytes[3]) << 24);
}

std::uint64_t read_u64(const std::uint8_t *bytes)
{
  std::uint64_t value = 0;
  for (int i = 0; i < 8; ++i) {
    value |= static_cast<std::uint64_t>(bytes[i]) << (8 * i);
  }
  return value;
}

io::RxPacket make_packet()
{
  io::RxPacket packet{};
  packet.angular_velocity_rad_s = {1.0f, -0.5f, 0.25f};
  packet.specific_force_m_s2 = {2.0f, -3.0f, 9.5f};
  packet.world_from_body_wxyz = {0.5f, 0.5f, 0.5f, 0.5f};
  packet.status_flags = static_cast<std::uint8_t>(io::kFlightReady | io::kAttitudeValid);
  packet.sample_timestamp_ns = 1234567890123456LL;
  packet.sequence = 0x12345678u;
  return packet;
}

bool same_payload(const io::RxPacket &actual, const io::RxPacket &expected)
{
  for (std::size_t i = 0; i < actual.angular_velocity_rad_s.size(); ++i) {
    if (!near(actual.angular_velocity_rad_s[i], expected.angular_velocity_rad_s[i])) return false;
    if (!near(actual.specific_force_m_s2[i], expected.specific_force_m_s2[i])) return false;
  }
  for (std::size_t i = 0; i < actual.world_from_body_wxyz.size(); ++i) {
    if (!near(actual.world_from_body_wxyz[i], expected.world_from_body_wxyz[i])) return false;
  }
  return actual.status_flags == expected.status_flags;
}

std::vector<io::RxPacket> feed_chunks(io::RxDecoder &decoder,
  const std::vector<std::uint8_t> &bytes, const std::vector<std::size_t> &chunk_sizes)
{
  std::vector<io::RxPacket> all;
  std::size_t offset = 0;
  std::size_t chunk = 0;
  while (offset < bytes.size()) {
    std::size_t count = chunk < chunk_sizes.size() ? chunk_sizes[chunk++] : bytes.size() - offset;
    if (count > bytes.size() - offset) count = bytes.size() - offset;
    const auto decoded = decoder.feed(bytes.data() + offset, count);
    all.insert(all.end(), decoded.begin(), decoded.end());
    offset += count;
  }
  return all;
}

void test_v2_layout()
{
  const auto packet = make_packet();
  const auto frame = io::encode_rx_frame(packet, io::ProtocolVersion::v2);
  check(frame.size() == io::kProtocolV2FrameSize, "v2 frame is 38 bytes");
  if (frame.size() != io::kProtocolV2FrameSize) return;

  // 参考字节，偏移与飞控固件必须完全一致：
  // AK | ver | seq LE | timestamp LE | gyro 3xi16 | accel 3xi16 | quat 4xi16 | status | CRC16 LE
  const std::vector<std::uint8_t> expected{
    'A', 'K', 2,
    0x78, 0x56, 0x34, 0x12,                                  // sequence 0x12345678
    0xC0, 0xBA, 0x8A, 0x3C, 0xD5, 0x62, 0x04, 0x00,          // timestamp 1234567890123456
    0xF4, 0x01, 0x06, 0xFF, 0x7D, 0x00,                      // gyro 1.0, -0.5, 0.25
    0xC8, 0x00, 0xD4, 0xFE, 0xB6, 0x03,                      // accel 2.0, -3.0, 9.5
    0x88, 0x13, 0x88, 0x13, 0x88, 0x13, 0x88, 0x13,          // quaternion 0.5 x4
    0x11,                                                     // kFlightReady | kAttitudeValid
  };
  check(frame.size() >= expected.size(), "v2 frame contains all header/payload bytes");
  for (std::size_t i = 0; i < expected.size() && i < frame.size(); ++i) {
    check(frame[i] == expected[i], "v2 byte layout matches reference");
  }
  check(read_u32(&frame[3]) == packet.sequence, "v2 sequence encoded little-endian");
  check(read_u64(&frame[7]) == static_cast<std::uint64_t>(packet.sample_timestamp_ns),
    "v2 sample_timestamp_ns encoded little-endian");
  check(read_u16(&frame[36]) == tools::crc16(frame.data(), 36),
    "v2 CRC covers bytes 0..35");
}

void test_v2_roundtrip_and_chunking()
{
  const auto packet = make_packet();
  const auto frame = io::encode_rx_frame(packet, io::ProtocolVersion::v2);

  {
    io::RxDecoder decoder(io::ProtocolVersion::v2);
    const auto decoded = decoder.feed(frame.data(), frame.size());
    check(decoded.size() == 1, "v2 whole frame decodes to one packet");
    if (decoded.size() == 1) {
      check(same_payload(decoded[0], packet), "v2 decoded payload matches encoded packet");
      check(decoded[0].sequence == packet.sequence, "v2 sequence survives roundtrip");
      check(decoded[0].sample_timestamp_ns == packet.sample_timestamp_ns,
        "v2 timestamp survives roundtrip");
    }
  }
  {
    io::RxDecoder decoder(io::ProtocolVersion::v2);
    const auto decoded = feed_chunks(decoder, frame, {1, 2, 3, 4, 5, 6, 7, 10});
    check(decoded.size() == 1, "v2 frame split across chunks decodes once");
    if (decoded.size() == 1) {
      check(same_payload(decoded[0], packet), "v2 chunked payload matches encoded packet");
      check(decoded[0].sequence == packet.sequence, "v2 chunked sequence");
      check(decoded[0].sample_timestamp_ns == packet.sample_timestamp_ns,
        "v2 chunked timestamp");
    }
  }
  {
    auto second = make_packet();
    second.sequence = 7;
    second.sample_timestamp_ns = 7654321098765432LL;
    const auto second_frame = io::encode_rx_frame(second, io::ProtocolVersion::v2);
    std::vector<std::uint8_t> stream = frame;
    stream.insert(stream.end(), second_frame.begin(), second_frame.end());
    io::RxDecoder decoder(io::ProtocolVersion::v2);
    const auto decoded = feed_chunks(decoder, stream, {3, 11, 17});
    check(decoded.size() == 2, "two back-to-back v2 frames decode");
    if (decoded.size() == 2) {
      check(decoded[0].sequence == packet.sequence, "first concatenated sequence");
      check(decoded[1].sequence == second.sequence, "second concatenated sequence");
      check(decoded[1].sample_timestamp_ns == second.sample_timestamp_ns,
        "second concatenated timestamp");
    }
  }
}

void test_v2_bad_crc_resync()
{
  const auto packet = make_packet();
  const auto good = io::encode_rx_frame(packet, io::ProtocolVersion::v2);

  {
    auto bad = good;
    bad[20] ^= 0xffu;
    io::RxDecoder decoder(io::ProtocolVersion::v2);
    const auto rejected = decoder.feed(bad.data(), bad.size());
    check(rejected.empty(), "v2 frame with bad CRC is rejected");

    auto next = make_packet();
    next.sequence = 99;
    const auto next_frame = io::encode_rx_frame(next, io::ProtocolVersion::v2);
    const auto decoded = decoder.feed(next_frame.data(), next_frame.size());
    check(decoded.size() == 1, "decoder recovers after bad CRC");
    if (decoded.size() == 1) check(decoded[0].sequence == 99, "recovered frame sequence");
  }

  {
    // 在一个坏帧头后放入完整有效帧：流水线先攒满 38 字节坏候选，CRC 失败后应在
    // 已缓冲数据里重新找到有效帧头，并跨输入块完成解码。
    std::vector<std::uint8_t> stream{'A', 'K', 2, 0x11, 0x11, 0x11, 0x11, 0x11};
    stream.insert(stream.end(), good.begin(), good.end());
    io::RxDecoder decoder(io::ProtocolVersion::v2);
    const auto decoded = feed_chunks(decoder, stream, {20, 26});
    check(decoded.size() == 1, "resync finds embedded valid frame");
    if (decoded.size() == 1) {
      check(decoded[0].sequence == packet.sequence, "resynced sequence");
      check(decoded[0].sample_timestamp_ns == packet.sample_timestamp_ns, "resynced timestamp");
    }
  }
}

void test_v1_compatibility()
{
  auto packet = make_packet();
  packet.sequence = 0xDEADBEEFu;
  packet.sample_timestamp_ns = 42;
  const auto frame = io::encode_rx_frame(packet, io::ProtocolVersion::v1);
  check(frame.size() == io::kProtocolV1FrameSize, "v1 frame is 25 bytes");
  if (frame.size() != io::kProtocolV1FrameSize) return;
  check(frame[0] == 'A' && frame[1] == 'K', "v1 header");
  check(read_u16(&frame[23]) == tools::crc16(frame.data(), 23), "v1 CRC covers bytes 0..22");

  io::RxDecoder decoder(io::ProtocolVersion::v1);
  const auto decoded = feed_chunks(decoder, frame, {3, 10});
  check(decoded.size() == 1, "v1 frame still decodes");
  if (decoded.size() == 1) {
    check(same_payload(decoded[0], packet), "v1 payload matches");
    check(decoded[0].sequence == 0, "v1 sequence stays 0");
    check(decoded[0].sample_timestamp_ns == 0, "v1 sample_timestamp_ns stays 0");
  }

  {
    auto bad = frame;
    bad[10] ^= 0x01u;
    io::RxDecoder rejector(io::ProtocolVersion::v1);
    check(rejector.feed(bad.data(), bad.size()).empty(), "v1 frame with bad CRC is rejected");
  }

  // 有效 v1 帧交给 v2 解码器必须不被接受，随后仍能接收真正的 v2 帧。
  {
    io::RxDecoder v2_decoder(io::ProtocolVersion::v2);
    check(v2_decoder.feed(frame.data(), frame.size()).empty(),
      "v2 decoder does not accept a v1 frame");

    std::vector<std::uint8_t> stream = frame;
    const auto v2_frame = io::encode_rx_frame(packet, io::ProtocolVersion::v2);
    stream.insert(stream.end(), v2_frame.begin(), v2_frame.end());
    io::RxDecoder mixed(io::ProtocolVersion::v2);
    const auto decoded_mixed = feed_chunks(mixed, stream, {7, 13, 25});
    check(decoded_mixed.size() == 1, "v2 decoder skips v1 frame and decodes v2 frame");
    if (decoded_mixed.size() == 1) {
      check(decoded_mixed[0].sequence == packet.sequence, "mixed stream v2 sequence");
      check(decoded_mixed[0].sample_timestamp_ns == packet.sample_timestamp_ns,
        "mixed stream v2 timestamp");
    }
  }

  // 危险情况：v1 帧偏移 2 的陀螺仪低字节恰好为 2，看起来像 v2 版本字节。
  // v2 解码器必须靠 38 字节 CRC 拒绝它，而不是悄悄当成 v2 帧。
  {
    auto tricky = packet;
    tricky.angular_velocity_rad_s[0] = 2.0f / io::kImuGyroScale;
    const auto tricky_frame = io::encode_rx_frame(tricky, io::ProtocolVersion::v1);
    check(tricky_frame[2] == 2, "tricky v1 frame has version-like byte");
    std::vector<std::uint8_t> padded = tricky_frame;
    padded.insert(padded.end(), 13, 0);
    io::RxDecoder v2_decoder(io::ProtocolVersion::v2);
    check(v2_decoder.feed(padded.data(), padded.size()).empty(),
      "v2 decoder rejects v1 frame whose byte 2 equals 2");

    const auto v2_frame = io::encode_rx_frame(packet, io::ProtocolVersion::v2);
    const auto decoded = v2_decoder.feed(v2_frame.data(), v2_frame.size());
    check(decoded.size() == 1, "v2 decoder recovers after rejecting tricky v1 frame");
  }
}

void test_quaternion_validation()
{
  auto packet = make_packet();
  packet.world_from_body_wxyz = {0.0f, 0.0f, 0.0f, 0.0f};
  packet.status_flags = static_cast<std::uint8_t>(io::kAttitudeValid);
  const auto frame = io::encode_rx_frame(packet, io::ProtocolVersion::v2);
  io::RxDecoder decoder(io::ProtocolVersion::v2);
  const auto decoded = decoder.feed(frame.data(), frame.size());
  check(decoded.size() == 1, "invalid quaternion frame still decodes");
  if (decoded.size() == 1) {
    check((decoded[0].status_flags & io::kAttitudeValid) == 0,
      "invalid quaternion clears kAttitudeValid");
    for (float component : decoded[0].world_from_body_wxyz) {
      check(component == 0.0f, "invalid quaternion is zeroed");
    }
  }
}

}  // namespace

int main()
{
  test_v2_layout();
  test_v2_roundtrip_and_chunking();
  test_v2_bad_crc_resync();
  test_v1_compatibility();
  test_quaternion_validation();
  if (failures != 0) {
    std::cerr << failures << " check(s) failed\n";
    return 1;
  }
  std::cout << "serial_protocol_test: all checks passed\n";
  return 0;
}
