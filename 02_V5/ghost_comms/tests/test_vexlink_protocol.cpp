#include "../common/vexlink_protocol.hpp"

#include <cassert>
#include <cstdint>
#include <cstring>

int main()
{
  const vexlink::Payload original{0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0xFF};
  vexlink::Payload decoded{};

  std::uint8_t radio_packet[vexlink::RADIO_PACKET_SIZE]{};
  assert(vexlink::encode_radio_payload(
      radio_packet, sizeof(radio_packet), original) == sizeof(radio_packet));
  assert(vexlink::decode_radio_payload(radio_packet, sizeof(radio_packet), decoded));
  assert(decoded == original);
  assert(!vexlink::decode_radio_payload(radio_packet, sizeof(radio_packet) - 1, decoded));

  radio_packet[0] = 0xFF;
  assert(!vexlink::decode_radio_payload(radio_packet, sizeof(radio_packet), decoded));
  radio_packet[0] = static_cast<std::uint8_t>(vexlink::MsgType::RADIO_PAYLOAD);
  radio_packet[1] = static_cast<std::uint8_t>(vexlink::PAYLOAD_SIZE - 1);
  assert(!vexlink::decode_radio_payload(radio_packet, sizeof(radio_packet), decoded));

  std::uint8_t serial_packet[vexlink::SERIAL_PAYLOAD_PACKET_SIZE]{};
  assert(vexlink::encode_serial_payload(
      serial_packet, sizeof(serial_packet), vexlink::MsgType::HOST_TO_RADIO,
      original) == sizeof(serial_packet));

  vexlink::HostSerialParser parser;
  vexlink::Payload received{};
  assert(!parser.feed('x', received));
  for (std::size_t i = 0; i < sizeof(serial_packet) - 1; ++i) {
    assert(!parser.feed(serial_packet[i], received));
  }
  assert(parser.feed(serial_packet[sizeof(serial_packet) - 1], received));
  assert(received == original);

  assert(vexlink::encode_serial_payload(
      serial_packet, sizeof(serial_packet), vexlink::MsgType::RADIO_TO_HOST,
      original) == sizeof(serial_packet));
  for (const std::uint8_t byte : serial_packet) {
    assert(!parser.feed(byte, received));
  }
  assert(parser.takeRejectedFrames() == 1);

  serial_packet[2] = static_cast<std::uint8_t>(vexlink::MsgType::HOST_TO_RADIO);
  serial_packet[3] = static_cast<std::uint8_t>(vexlink::PAYLOAD_SIZE + 1);
  for (const std::uint8_t byte : serial_packet) {
    assert(!parser.feed(byte, received));
  }
  assert(parser.takeRejectedFrames() == 1);

  assert(vexlink::encode_serial_payload(
      serial_packet, sizeof(serial_packet), vexlink::MsgType::HOST_TO_RADIO,
      original) == sizeof(serial_packet));
  bool parsed = false;
  for (const std::uint8_t byte : serial_packet) {
    parsed = parser.feed(byte, received) || parsed;
  }
  assert(parsed);
  assert(received == original);

  const vexlink::Payload reserved{0x70, 0x52, 0x61, 0x7D, 0xAA, 0xBB, 0x70};
  const std::uint8_t escaped_expected[]{
    0xAA, 0xBB, 0x11, 0x07, 0x7D, 0x50, 0x52, 0x61, 0x7D, 0x5D, 0xAA, 0xBB, 0x7D, 0x50
  };
  std::uint8_t escaped[vexlink::HOST_MAX_PACKET_SIZE]{};
  const auto escaped_size = vexlink::encode_serial_payload(
    escaped, sizeof(escaped), vexlink::MsgType::HOST_TO_RADIO, reserved);
  assert(escaped_size == sizeof(escaped_expected));
  assert(std::memcmp(escaped, escaped_expected, escaped_size) == 0);
  assert(vexlink::encode_serial_payload(
      escaped, sizeof(serial_packet), vexlink::MsgType::HOST_TO_RADIO, reserved) == 0);

  for (std::size_t i = 0; i + 1 < escaped_size; ++i) {
    assert(!parser.feed(escaped[i], received));
  }
  assert(parser.feed(escaped[escaped_size - 1], received));
  assert(received == reserved);
  assert(parser.takeRejectedFrames() == 0);

  for (std::size_t i = 0; i < vexlink::SERIAL_HEADER_SIZE; ++i) {
    assert(!parser.feed(escaped[i], received));
  }
  assert(!parser.feed(vexlink::HOST_ESCAPE, received));
  for (std::size_t i = 0; i + 1 < sizeof(serial_packet); ++i) {
    assert(!parser.feed(serial_packet[i], received));
  }
  assert(parser.feed(serial_packet[sizeof(serial_packet) - 1], received));
  assert(received == original);
  assert(parser.takeRejectedFrames() == 1);

  vexlink::PayloadQueue queue;
  for (std::size_t i = 0; i < vexlink::HOST_PAYLOAD_QUEUE_CAPACITY; ++i) {
    vexlink::Payload payload{};
    payload[0] = static_cast<std::uint8_t>(i);
    assert(queue.push(payload));
  }
  assert(!queue.push(original));
  for (std::size_t i = 0; i < vexlink::HOST_PAYLOAD_QUEUE_CAPACITY; ++i) {
    assert(queue.pop(decoded));
    assert(decoded[0] == i);
  }
  assert(!queue.pop(decoded));

  return 0;
}
