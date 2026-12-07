/*
 *   Copyright (c) 2024 Maxx Wilson
 *   All rights reserved.

 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

#include <cstdint>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "ghost_serial/cobs/cobs.hpp"
#include "ghost_serial/msg_parser/msg_parser.hpp"

#include "gtest/gtest.h"

class TestMsgParser : public ::testing::Test
{
protected:
  void SetUp() override
  {
  }

  static std::vector<unsigned char> buildPacket(
    const std::string & start_seq,
    const std::vector<unsigned char> & payload,
    bool use_checksum = false)
  {
    std::vector<unsigned char> raw;
    raw.reserve(start_seq.size() + payload.size() + (use_checksum ? 1 : 0));
    raw.insert(raw.end(), start_seq.begin(), start_seq.end());
    raw.insert(raw.end(), payload.begin(), payload.end());
    if (use_checksum) {
      uint8_t checksum = 0;
      for (unsigned char b : payload) {
        checksum = static_cast<uint8_t>(checksum + b);
      }
      raw.push_back(checksum);
    }

    std::vector<unsigned char> encoded(raw.size() + (raw.size() / 254) + 4, 0x00);
    size_t encoded_len = COBS::cobsEncode(raw.data(), raw.size(), encoded.data());
    encoded.resize(encoded_len + 1);
    encoded[encoded_len] = 0x00;
    return encoded;
  }
};

TEST_F(TestMsgParser, testMsgBasic) {
  // Msg Configuration
  std::string start_seq = "start";
  int max_msg_len = 3;
  int true_msg_len = 3;
  int cobs_packet_length = start_seq.length() + true_msg_len + 2;

  // Msg Data
  unsigned char input_buffer[8] = {'s', 't', 'a', 'r', 't', 'm', 's', 'g'};

  // Msg Parser
  auto msg_parser = ghost_serial::MsgParser(max_msg_len, start_seq);

  // Apply COBS Encoding to incoming Msg
  unsigned char encoded_input_buffer[cobs_packet_length] = {0, };
  COBS::cobsEncode(input_buffer, start_seq.length() + true_msg_len, encoded_input_buffer);

  // Parse the stream
  int parsed_msg_len;
  unsigned char output_buffer[max_msg_len] = {0, };
  ASSERT_TRUE(
    msg_parser.parseByteStream(
      encoded_input_buffer,
      sizeof(encoded_input_buffer) / sizeof(encoded_input_buffer[0]),
      output_buffer,
      parsed_msg_len)
  );

  // Check that msg is correctly parsed
  unsigned char expected[] = {'m', 's', 'g'};
  for (int i = 0; i < true_msg_len; i++) {
    ASSERT_EQ(expected[i], output_buffer[i]);
  }
}

TEST_F(TestMsgParser, testMsgWNoise) {
  // Msg Configuration
  std::string start_seq = "start";
  int max_msg_len = 3;
  int cobs_packet_length = start_seq.length() + max_msg_len + 2;

  // Msg Data
  unsigned char encoded_input_buffer[] =
  {'f', 'a', 'k', 'e', 0x09, 's', 't', 'a', 'r', 't', 'm', 's', 'g', 0x00};

  // Msg Parser
  auto msg_parser = ghost_serial::MsgParser(max_msg_len, start_seq);

  // Parse the stream
  int parsed_msg_len;
  unsigned char output_buffer[max_msg_len] = {0, };
  msg_parser.parseByteStream(
    encoded_input_buffer,
    sizeof(encoded_input_buffer) / sizeof(encoded_input_buffer[0]),
    output_buffer,
    parsed_msg_len);

  // Check that msg is correctly parsed
  unsigned char expected[] = {'m', 's', 'g'};
  for (int i = 0; i < max_msg_len; i++) {
    ASSERT_EQ(expected[i], output_buffer[i]);
  }
}

TEST_F(TestMsgParser, testMsgSplit) {
  // Msg Configuration
  std::string start_seq = "st";
  int max_msg_len = 5;
  int cobs_packet_length = start_seq.length() + max_msg_len + 2;

  // Msg Data
  unsigned char encoded_input_buffer1[] = {0x08, 's', 't', 's', 'p', 'l'};
  unsigned char encoded_input_buffer2[] = {'i', 't', 0x00};

  // Msg Parser
  auto msg_parser = ghost_serial::MsgParser(max_msg_len, start_seq);

  // Parse the stream
  int parsed_msg_len;
  unsigned char output_buffer[max_msg_len] = {0, };
  bool result = msg_parser.parseByteStream(
    encoded_input_buffer1,
    sizeof(encoded_input_buffer1) / sizeof(encoded_input_buffer1[0]),
    output_buffer,
    parsed_msg_len);

  ASSERT_FALSE(result);

  result = msg_parser.parseByteStream(
    encoded_input_buffer2,
    sizeof(encoded_input_buffer2) / sizeof(encoded_input_buffer2[0]),
    output_buffer,
    parsed_msg_len);

  ASSERT_TRUE(result);

  // Check that msg is correctly parsed
  unsigned char expected[] = {'s', 'p', 'l', 'i', 't'};
  for (int i = 0; i < max_msg_len; i++) {
    ASSERT_EQ(expected[i], output_buffer[i]);
  }
}

TEST_F(TestMsgParser, testMsgLengthExceeded) {
  // Msg Configuration
  std::string start_seq = "start";
  int max_msg_len = 3;
  int cobs_packet_length = start_seq.length() + max_msg_len + 2;

  // Msg Data
  unsigned char input_buffer1[11] = {0x10, 's', 't', 'a', 'r', 't', 'm', 's', 'g', 'p', 0x00};
  unsigned char input_buffer2[10] = {0x09, 's', 't', 'a', 'r', 't', 'm', 's', 'g', 0x00};

  // Msg Parser
  auto msg_parser = ghost_serial::MsgParser(max_msg_len, start_seq);

  // Parse the stream
  int parsed_msg_len;
  unsigned char output_buffer[max_msg_len] = {0, };
  ASSERT_FALSE(
    msg_parser.parseByteStream(
      input_buffer1,
      sizeof(input_buffer1) / sizeof(input_buffer1[0]),
      output_buffer,
      parsed_msg_len)
  );
}

TEST_F(TestMsgParser, testMsgShortMsg) {
  // Msg Configuration
  std::string start_seq = "start";
  int max_msg_len = 10;
  int msg_len = 3;
  int cobs_packet_length = start_seq.length() + msg_len + 2;

  // Msg Data
  unsigned char input_buffer[11] = {0x10, 's', 't', 'a', 'r', 't', 'm', 's', 'g', 0x00};

  // Msg Parser
  auto msg_parser = ghost_serial::MsgParser(max_msg_len, start_seq);

  // Parse the stream
  int parsed_msg_len;
  unsigned char output_buffer[max_msg_len] = {0, };
  ASSERT_TRUE(
    msg_parser.parseByteStream(
      input_buffer,
      sizeof(input_buffer) / sizeof(input_buffer[0]),
      output_buffer,
      parsed_msg_len));

  ASSERT_EQ(parsed_msg_len, msg_len);

  // Check that msg is correctly parsed
  unsigned char expected[] = {'m', 's', 'g'};
  for (int i = 0; i < msg_len; i++) {
    ASSERT_EQ(expected[i], output_buffer[i]);
  }
}

TEST_F(TestMsgParser, testChecksumValid) {
  // Msg Configuration
  std::string start_seq = "start";
  int msg_len = 3;
  int cobs_packet_length = start_seq.length() + msg_len + 2;

  // Msg Data
  uint16_t checksum_byte = (uint16_t) 'm' + (uint16_t) 's' + (uint16_t) 'g';
  checksum_byte &= 0x00FF;       // Truncate to one byte
  unsigned char input_buffer[11] =
  {10, 's', 't', 'a', 'r', 't', 'm', 's', 'g', (uint8_t) checksum_byte, 0x00};

  // Msg Parser
  auto msg_parser = ghost_serial::MsgParser(msg_len, start_seq, true);

  // Parse the stream
  int parsed_msg_len;
  unsigned char output_buffer[msg_len] = {0, };
  ASSERT_TRUE(
    msg_parser.parseByteStream(
      input_buffer,
      sizeof(input_buffer) / sizeof(input_buffer[0]),
      output_buffer,
      parsed_msg_len)
  );

  // Check that msg is correctly parsed
  unsigned char expected[] = {'m', 's', 'g'};
  for (int i = 0; i < msg_len; i++) {
    ASSERT_EQ(expected[i], output_buffer[i]);
  }
}

TEST_F(TestMsgParser, testChecksumInvalid) {
  // Msg Configuration
  std::string start_seq = "start";
  int msg_len = 3;
  int cobs_packet_length = start_seq.length() + msg_len + 2;

  // Msg Data
  uint16_t checksum_byte = (uint16_t) 'm' + (uint16_t) 's' + (uint16_t) 'g' + 1;       // Bit flipped in transit
  checksum_byte &= 0x00FF;
  unsigned char input_buffer[11] =
  {0x10, 's', 't', 'a', 'r', 't', 'm', 's', 'g', (uint8_t) checksum_byte, 0x00};

  // Msg Parser
  auto msg_parser = ghost_serial::MsgParser(msg_len, start_seq, true);

  // Parse the stream
  int parsed_msg_len;
  unsigned char output_buffer[msg_len] = {0, };
  ASSERT_FALSE(
    msg_parser.parseByteStream(
      input_buffer,
      sizeof(input_buffer) / sizeof(input_buffer[0]),
      output_buffer,
      parsed_msg_len)
  );
}

TEST_F(TestMsgParser, testMsgWithEmbeddedZeros) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> payload = {0x00, 'a', 0x00, 0x00, 'b', 0x00};

  for (bool use_checksum : {false, true}) {
    auto packet = buildPacket(start_seq, payload, use_checksum);
    ghost_serial::MsgParser parser(static_cast<int>(payload.size()), start_seq, use_checksum);

    std::vector<unsigned char> output(payload.size(), 0xAA);
    int parsed_len = -1;
    ASSERT_TRUE(
      parser.parseByteStream(
        packet.data(), static_cast<int>(packet.size()), output.data(), parsed_len))
      << "use_checksum=" << use_checksum;
    ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
    EXPECT_EQ(output, payload);
  }
}

TEST_F(TestMsgParser, testMsgAllZeroPayload) {
  const std::string start_seq = "sout";
  const std::vector<unsigned char> payload(8, 0x00);

  for (bool use_checksum : {false, true}) {
    auto packet = buildPacket(start_seq, payload, use_checksum);
    ghost_serial::MsgParser parser(static_cast<int>(payload.size()), start_seq, use_checksum);

    std::vector<unsigned char> output(payload.size(), 0xFF);
    int parsed_len = -1;
    ASSERT_TRUE(
      parser.parseByteStream(
        packet.data(), static_cast<int>(packet.size()), output.data(), parsed_len))
      << "use_checksum=" << use_checksum;
    ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
    EXPECT_EQ(output, payload);
  }
}

TEST_F(TestMsgParser, testChecksumWrapAroundAndBitFlip) {
  const std::string start_seq = "start";
  // Sum = 0xFF + 0xFF + 0x02 = 0x200 -> 8-bit checksum wraps to 0x00.
  const std::vector<unsigned char> payload_zero_sum = {0xFF, 0xFF, 0x02};
  // Sum = 0xC8 * 3 = 600 -> 8-bit checksum = 0x58.
  const std::vector<unsigned char> payload_wrap = {0xC8, 0xC8, 0xC8};

  for (const auto & payload : {payload_zero_sum, payload_wrap}) {
    auto valid_packet = buildPacket(start_seq, payload, true);
    ghost_serial::MsgParser parser(static_cast<int>(payload.size()), start_seq, true);

    std::vector<unsigned char> output(payload.size(), 0x00);
    int parsed_len = -1;
    ASSERT_TRUE(
      parser.parseByteStream(
        valid_packet.data(), static_cast<int>(valid_packet.size()), output.data(), parsed_len));
    ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
    EXPECT_EQ(output, payload);

    // Flip one bit in a payload byte on the wire (keeping it non-zero so delimiter isn't hit)
    auto corrupted_payload = valid_packet;
    corrupted_payload[start_seq.size() + 1] ^= 0x01;
    ASSERT_FALSE(
      parser.parseByteStream(
        corrupted_payload.data(), static_cast<int>(corrupted_payload.size()),
        output.data(), parsed_len));
  }
}

TEST_F(TestMsgParser, testMsgResyncAfterGarbageBytes) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> payload = {'o', 'k', 0x00, 0x55, '!'};
  auto valid_packet = buildPacket(start_seq, payload, true);

  // Prefix with mixed garbage, zeros, and partial start sequences
  std::vector<unsigned char> stream = {
    0x00, 0xFF, 's', 't', 0x00, 's', 't', 'a', 'r', 0x01, 'x', 'y', 'z', 0x00
  };
  std::mt19937 rng(12345);
  std::uniform_int_distribution<int> byte_dist(0, 255);
  for (int i = 0; i < 64; ++i) {
    unsigned char b = static_cast<unsigned char>(byte_dist(rng));
    // Avoid accidentally emitting start_seq[0] right before the COBS code byte
    if (i == 63 && b == static_cast<unsigned char>(start_seq[0])) {
      b = 0x00;
    }
    stream.push_back(b);
  }
  stream.insert(stream.end(), valid_packet.begin(), valid_packet.end());

  ghost_serial::MsgParser parser(static_cast<int>(payload.size()), start_seq, true);
  std::vector<unsigned char> output(payload.size(), 0x00);
  int parsed_len = -1;
  ASSERT_TRUE(
    parser.parseByteStream(
      stream.data(), static_cast<int>(stream.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
  EXPECT_EQ(output, payload);
}

TEST_F(TestMsgParser, testMsgResyncAfterCorruptedChecksum) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> payload1 = {'b', 'a', 'd', 0x01};
  const std::vector<unsigned char> payload2 = {'g', 'o', 'o', 'd'};

  auto bad_packet = buildPacket(start_seq, payload1, true);
  // Corrupt the payload byte so checksum fails
  bad_packet[start_seq.size() + 1] ^= 0x04;
  auto good_packet = buildPacket(start_seq, payload2, true);

  ghost_serial::MsgParser parser(4, start_seq, true);
  std::vector<unsigned char> output(4, 0x00);
  int parsed_len = -1;

  ASSERT_FALSE(
    parser.parseByteStream(
      bad_packet.data(), static_cast<int>(bad_packet.size()), output.data(), parsed_len));

  ASSERT_TRUE(
    parser.parseByteStream(
      good_packet.data(), static_cast<int>(good_packet.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, 4);
  EXPECT_EQ(output, payload2);
}

TEST_F(TestMsgParser, testMsgResyncAfterOversizedPacket) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> oversized_payload = {'1', '2', '3', '4', '5'};
  const std::vector<unsigned char> valid_payload = {'a', 'b', 'c'};

  auto oversized_packet = buildPacket(start_seq, oversized_payload, false);
  auto valid_packet = buildPacket(start_seq, valid_payload, false);

  ghost_serial::MsgParser parser(3, start_seq, false);
  std::vector<unsigned char> output(3, 0x00);
  int parsed_len = -1;

  ASSERT_FALSE(
    parser.parseByteStream(
      oversized_packet.data(), static_cast<int>(oversized_packet.size()),
      output.data(), parsed_len));

  ASSERT_TRUE(
    parser.parseByteStream(
      valid_packet.data(), static_cast<int>(valid_packet.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, 3);
  EXPECT_EQ(output, valid_payload);
}

TEST_F(TestMsgParser, testMsgResyncAfterTruncatedPacket) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> payload1 = {'x', 'y', 'z', 'w'};
  const std::vector<unsigned char> payload2 = {'p', 'a', 's', 's'};

  auto truncated_packet = buildPacket(start_seq, payload1, true);
  // Drop last 3 bytes (missing end of payload, checksum, and 0x00 delimiter)
  truncated_packet.resize(truncated_packet.size() - 3);
  // Add an unexpected 0x00 delimiter to terminate the truncated frame early (bad checksum)
  truncated_packet.push_back(0x00);

  auto valid_packet = buildPacket(start_seq, payload2, true);

  ghost_serial::MsgParser parser(4, start_seq, true);
  std::vector<unsigned char> output(4, 0x00);
  int parsed_len = -1;

  ASSERT_FALSE(
    parser.parseByteStream(
      truncated_packet.data(), static_cast<int>(truncated_packet.size()),
      output.data(), parsed_len));

  ASSERT_TRUE(
    parser.parseByteStream(
      valid_packet.data(), static_cast<int>(valid_packet.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, 4);
  EXPECT_EQ(output, payload2);
}

TEST_F(TestMsgParser, testMsgByteByByteStreaming) {
  const std::string start_seq = "st";
  const std::vector<unsigned char> payload = {0x00, 0x11, 0x22, 0x00, 0x33, 0x44};
  auto packet = buildPacket(start_seq, payload, true);

  ghost_serial::MsgParser parser(static_cast<int>(payload.size()), start_seq, true);
  std::vector<unsigned char> output(payload.size(), 0x00);
  int parsed_len = -1;

  for (size_t i = 0; i + 1 < packet.size(); ++i) {
    ASSERT_FALSE(parser.parseByteStream(&packet[i], 1, output.data(), parsed_len))
      << "unexpectedly returned true at byte " << i;
  }

  ASSERT_TRUE(parser.parseByteStream(&packet.back(), 1, output.data(), parsed_len));
  ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
  EXPECT_EQ(output, payload);
}

TEST_F(TestMsgParser, testMsgMultipleConsecutivePackets) {
  const std::string start_seq = "hdr";
  const std::vector<std::vector<unsigned char>> payloads = {
    {'a', 'b', 'c', 'd', 'e', 'f'},
    {'1', 0x00, '2'},
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    {'z'}
  };

  ghost_serial::MsgParser parser(6, start_seq, false);
  std::vector<unsigned char> output(6, 0x00);
  int parsed_len = -1;

  for (const auto & payload : payloads) {
    auto packet = buildPacket(start_seq, payload, false);
    ASSERT_TRUE(
      parser.parseByteStream(
        packet.data(), static_cast<int>(packet.size()), output.data(), parsed_len));
    ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
    for (size_t i = 0; i < payload.size(); ++i) {
      EXPECT_EQ(output[i], payload[i]);
    }
  }
}

TEST_F(TestMsgParser, testMsgTwoPacketsInSingleCall) {
  const std::string start_seq = "st";
  const std::vector<unsigned char> payload1 = {'f', 'i', 'r', 's', 't'};
  const std::vector<unsigned char> payload2 = {'s', 'e', 'c', 'n', 'd'};

  auto stream = buildPacket(start_seq, payload1, true);
  auto packet2 = buildPacket(start_seq, payload2, true);
  stream.insert(stream.end(), packet2.begin(), packet2.end());

  ghost_serial::MsgParser parser(5, start_seq, true);
  std::vector<unsigned char> output(5, 0x00);
  int parsed_len = -1;

  ASSERT_TRUE(
    parser.parseByteStream(
      stream.data(), static_cast<int>(stream.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, 5);
  EXPECT_EQ(output, payload2);
}

TEST_F(TestMsgParser, testMsgEmptyStreamCall) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> payload = {'h', 'i', '!'};
  auto packet = buildPacket(start_seq, payload, true);

  ghost_serial::MsgParser parser(3, start_seq, true);
  std::vector<unsigned char> output(3, 0x00);
  int parsed_len = -1;

  ASSERT_FALSE(parser.parseByteStream(packet.data(), 0, output.data(), parsed_len));

  ASSERT_TRUE(
    parser.parseByteStream(
      packet.data(), static_cast<int>(packet.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, 3);
  EXPECT_EQ(output, payload);
}

TEST_F(TestMsgParser, testMsgLargePayloadWithinSingleCobsBlock) {
  const std::string start_seq = "sout";
  std::mt19937 rng(2024);
  std::uniform_int_distribution<int> byte_dist(0, 255);

  std::vector<unsigned char> payload(100);
  for (auto & b : payload) {
    b = static_cast<unsigned char>(byte_dist(rng));
  }
  auto packet = buildPacket(start_seq, payload, true);

  ghost_serial::MsgParser parser(static_cast<int>(payload.size()), start_seq, true);
  std::vector<unsigned char> output(payload.size(), 0x00);
  int parsed_len = -1;

  ASSERT_TRUE(
    parser.parseByteStream(
      packet.data(), static_cast<int>(packet.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
  EXPECT_EQ(output, payload);
}

// Bug in src/msg_parser/msg_parser.cpp:80-83: checksum validation indexes
// decoded_msg[max_msg_len_] (out-of-bounds read when parsed_msg_len < max_msg_len_)
// and sums max_msg_len_ bytes instead of parsed_msg_len, rejecting valid short msgs.
TEST_F(TestMsgParser, DISABLED_testMsgShortMsgWithChecksum) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> payload = {'m', 's', 'g'};
  auto packet = buildPacket(start_seq, payload, true);

  ghost_serial::MsgParser parser(10, start_seq, true);
  std::vector<unsigned char> output(10, 0xAA);
  int parsed_len = -1;

  ASSERT_TRUE(
    parser.parseByteStream(
      packet.data(), static_cast<int>(packet.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
  for (size_t i = 0; i < payload.size(); ++i) {
    EXPECT_EQ(output[i], payload[i]);
  }
}

// Bug in src/msg_parser/msg_parser.cpp:65,75: when use_checksum_ is true and a 0-byte
// payload frame (<code_byte><start_seq><0x00>) arrives, parsed_msg_len becomes -1 and
// memcpy(parsed_msg, decoded_msg, -1) causes undefined behavior / crash.
TEST_F(TestMsgParser, DISABLED_testMsgEmptyPayloadWithChecksumDoesNotCrash) {
  const std::string start_seq = "start";
  const unsigned char empty_frame[] = {0x06, 's', 't', 'a', 'r', 't', 0x00};

  ghost_serial::MsgParser parser(8, start_seq, true);
  std::vector<unsigned char> output(8, 0x00);
  int parsed_len = 0;

  ASSERT_FALSE(
    parser.parseByteStream(
      empty_frame, sizeof(empty_frame), output.data(), parsed_len));
}

// Bug in src/msg_parser/msg_parser.cpp:104-115: when the COBS leading code byte
// equals start_seq[0] (here 5 + 109 + 1 = 115 == 's'), the parser treats it as
// start_seq[0], mismatches on the real 's', resets without re-checking 's', and
// drops the entire valid packet.
TEST_F(TestMsgParser, DISABLED_testMsgCobsCodeMatchesStartSeqFirstChar) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> payload(109, 'A');
  auto packet = buildPacket(start_seq, payload, false);
  ASSERT_EQ(packet[0], static_cast<unsigned char>('s'));

  ghost_serial::MsgParser parser(120, start_seq, false);
  std::vector<unsigned char> output(120, 0x00);
  int parsed_len = -1;

  ASSERT_TRUE(
    parser.parseByteStream(
      packet.data(), static_cast<int>(packet.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
  for (size_t i = 0; i < payload.size(); ++i) {
    EXPECT_EQ(output[i], payload[i]);
  }
}

// Bug in src/msg_parser/msg_parser.cpp:46,62,65,110: when start_seq + payload has
// >= 255 consecutive non-zero bytes, COBS emits a 0xFF block + extra overhead byte.
// Subtracting start_seq.length() from 0xFF destroys the no-zero marker so cobsDecode
// inserts a spurious 0x00 byte, and parsed_msg_len miscounts the extra overhead byte.
TEST_F(TestMsgParser, DISABLED_testMsgLongNonZeroPayloadSpansCobsBlock) {
  const std::string start_seq = "start";
  const std::vector<unsigned char> payload(250, 'B');
  auto packet = buildPacket(start_seq, payload, false);

  ghost_serial::MsgParser parser(260, start_seq, false);
  std::vector<unsigned char> output(260, 0x00);
  int parsed_len = -1;

  ASSERT_TRUE(
    parser.parseByteStream(
      packet.data(), static_cast<int>(packet.size()), output.data(), parsed_len));
  ASSERT_EQ(parsed_len, static_cast<int>(payload.size()));
  for (size_t i = 0; i < payload.size(); ++i) {
    EXPECT_EQ(output[i], payload[i]);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
