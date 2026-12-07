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
#include <vector>

#include "ghost_serial/cobs/cobs.hpp"

#include "gtest/gtest.h"

class TestCOBS : public ::testing::Test
{
protected:
  void SetUp() override
  {
  }
};

TEST_F(TestCOBS, testCOBSEncode) {
  unsigned char input_buffer[] = {'t', 'e', '\x00', 's', 't'};
  unsigned char output_buffer[6] = {0, };

  COBS::cobsEncode(input_buffer, sizeof(input_buffer), output_buffer);

  unsigned char expected[] = {3, 't', 'e', 3, 's', 't'};


  for (int i = 0; i < sizeof(expected); i++) {
    ASSERT_EQ(expected[i], output_buffer[i]);
  }
}

TEST_F(TestCOBS, testCOBSDecode) {
  unsigned char input_buffer[] = {3, 't', 'e', 3, 's', 't'};
  unsigned char output_buffer[6] = {0, };

  COBS::cobsDecode(input_buffer, sizeof(input_buffer), output_buffer);

  unsigned char expected[] = {'t', 'e', '\x00', 's', 't'};


  for (int i = 0; i < sizeof(expected); i++) {
    ASSERT_EQ(expected[i], output_buffer[i]);
  }
}

TEST_F(TestCOBS, testCOBSDecodeSerialData) {
  unsigned char input_buffer[] = {0x05, 0x73, 0x6f, 0x75, 0x74, 2, 2, 1, 1, 0};
  unsigned char output_buffer[10] = {0, };
  int num = COBS::cobsDecode(input_buffer, sizeof(input_buffer), output_buffer);
  ASSERT_EQ(num, 9);
  unsigned char expected[] = {'s', 'o', 'u', 't', 0x00, 0x02, 0x00, 0x00};


  for (int i = 0; i < sizeof(expected); i++) {
    ASSERT_EQ(expected[i], output_buffer[i]);
  }
}

TEST_F(TestCOBS, testCOBSRoundTripEmpty) {
  uint8_t input[1] = {0};
  uint8_t encoded[4] = {0xAA, 0xAA, 0xAA, 0xAA};
  uint8_t decoded[4] = {0xBB, 0xBB, 0xBB, 0xBB};

  size_t encoded_len = COBS::cobsEncode(input, 0, encoded);
  EXPECT_EQ(encoded_len, 1u);
  EXPECT_EQ(encoded[0], 0x01);

  size_t decoded_len = COBS::cobsDecode(encoded, encoded_len, decoded);
  EXPECT_EQ(decoded_len, 0u);
}

TEST_F(TestCOBS, testCOBSRoundTripSingleZero) {
  const uint8_t input[] = {0x00};
  uint8_t encoded[4] = {0};
  uint8_t decoded[4] = {0xFF, 0xFF, 0xFF, 0xFF};

  size_t encoded_len = COBS::cobsEncode(input, sizeof(input), encoded);
  ASSERT_EQ(encoded_len, 2u);
  EXPECT_EQ(encoded[0], 0x01);
  EXPECT_EQ(encoded[1], 0x01);

  size_t decoded_len = COBS::cobsDecode(encoded, encoded_len, decoded);
  ASSERT_EQ(decoded_len, 1u);
  EXPECT_EQ(decoded[0], 0x00);
}

TEST_F(TestCOBS, testCOBSRoundTripSingleNonZero) {
  const uint8_t input[] = {0x42};
  uint8_t encoded[4] = {0};
  uint8_t decoded[4] = {0};

  size_t encoded_len = COBS::cobsEncode(input, sizeof(input), encoded);
  ASSERT_EQ(encoded_len, 2u);
  EXPECT_EQ(encoded[0], 0x02);
  EXPECT_EQ(encoded[1], 0x42);

  size_t decoded_len = COBS::cobsDecode(encoded, encoded_len, decoded);
  ASSERT_EQ(decoded_len, 1u);
  EXPECT_EQ(decoded[0], 0x42);
}

TEST_F(TestCOBS, testCOBSRoundTripAllZeros) {
  const std::vector<size_t> lengths = {1, 2, 16, 254, 255, 512};
  for (size_t len : lengths) {
    std::vector<uint8_t> input(len, 0x00);
    std::vector<uint8_t> encoded(len + 2, 0xAA);
    std::vector<uint8_t> decoded(len + 2, 0xBB);

    size_t encoded_len = COBS::cobsEncode(input.data(), input.size(), encoded.data());
    ASSERT_EQ(encoded_len, len + 1) << "len=" << len;
    for (size_t i = 0; i < encoded_len; ++i) {
      EXPECT_EQ(encoded[i], 0x01) << "len=" << len << " i=" << i;
    }

    size_t decoded_len = COBS::cobsDecode(encoded.data(), encoded_len, decoded.data());
    ASSERT_EQ(decoded_len, len) << "len=" << len;
    for (size_t i = 0; i < len; ++i) {
      EXPECT_EQ(decoded[i], 0x00) << "len=" << len << " i=" << i;
    }
  }
}

TEST_F(TestCOBS, testCOBSRoundTrip253NonZeroBytes) {
  std::vector<uint8_t> input(253);
  for (size_t i = 0; i < input.size(); ++i) {
    input[i] = static_cast<uint8_t>(i + 1);
  }
  std::vector<uint8_t> encoded(256, 0xAA);
  std::vector<uint8_t> decoded(256, 0x00);

  size_t encoded_len = COBS::cobsEncode(input.data(), input.size(), encoded.data());
  ASSERT_EQ(encoded_len, 254u);
  EXPECT_EQ(encoded[0], 0xFE);
  for (size_t i = 0; i < encoded_len; ++i) {
    EXPECT_NE(encoded[i], 0x00);
  }
  EXPECT_EQ(encoded[254], 0xAA);

  size_t decoded_len = COBS::cobsDecode(encoded.data(), encoded_len, decoded.data());
  ASSERT_EQ(decoded_len, input.size());
  EXPECT_EQ(std::memcmp(decoded.data(), input.data(), input.size()), 0);
}

TEST_F(TestCOBS, testCOBSRoundTrip254NonZeroBytes) {
  std::vector<uint8_t> input(254);
  for (size_t i = 0; i < input.size(); ++i) {
    input[i] = static_cast<uint8_t>(i + 1);
  }
  // Allocate 1 extra guard byte because cobsEncode writes 1 byte past returned length (see DISABLED test).
  std::vector<uint8_t> encoded(256, 0x00);
  std::vector<uint8_t> decoded(256, 0x00);

  size_t encoded_len = COBS::cobsEncode(input.data(), input.size(), encoded.data());
  ASSERT_EQ(encoded_len, 255u);
  EXPECT_EQ(encoded[0], 0xFF);
  for (size_t i = 0; i < encoded_len; ++i) {
    EXPECT_NE(encoded[i], 0x00);
  }

  size_t decoded_len = COBS::cobsDecode(encoded.data(), encoded_len, decoded.data());
  ASSERT_EQ(decoded_len, input.size());
  EXPECT_EQ(std::memcmp(decoded.data(), input.data(), input.size()), 0);
}

// Bug in src/cobs/cobs.cpp:38: for inputs ending on a multiple of 254 non-zero bytes,
// *codep = code writes 0x01 one byte past the returned encoded length (out-of-bounds write).
TEST_F(TestCOBS, DISABLED_testCOBSEncode254NonZeroDoesNotWritePastReturnedLength) {
  std::vector<uint8_t> input(254);
  for (size_t i = 0; i < input.size(); ++i) {
    input[i] = static_cast<uint8_t>(i + 1);
  }
  std::vector<uint8_t> encoded(256, 0xAA);

  size_t encoded_len = COBS::cobsEncode(input.data(), input.size(), encoded.data());
  ASSERT_EQ(encoded_len, 255u);
  EXPECT_EQ(encoded[255], 0xAA);
}

TEST_F(TestCOBS, testCOBSRoundTrip255NonZeroBytes) {
  std::vector<uint8_t> input(255);
  for (size_t i = 0; i < input.size(); ++i) {
    input[i] = static_cast<uint8_t>((i % 255) + 1);
  }
  std::vector<uint8_t> encoded(260, 0xAA);
  std::vector<uint8_t> decoded(260, 0x00);

  size_t encoded_len = COBS::cobsEncode(input.data(), input.size(), encoded.data());
  ASSERT_EQ(encoded_len, 257u);
  EXPECT_EQ(encoded[0], 0xFF);
  EXPECT_EQ(encoded[255], 0x02);
  EXPECT_EQ(encoded[256], input[254]);
  for (size_t i = 0; i < encoded_len; ++i) {
    EXPECT_NE(encoded[i], 0x00);
  }

  size_t decoded_len = COBS::cobsDecode(encoded.data(), encoded_len, decoded.data());
  ASSERT_EQ(decoded_len, input.size());
  EXPECT_EQ(std::memcmp(decoded.data(), input.data(), input.size()), 0);
}

TEST_F(TestCOBS, testCOBSRoundTrip254NonZeroFollowedByZero) {
  std::vector<uint8_t> input(255);
  for (size_t i = 0; i < 254; ++i) {
    input[i] = static_cast<uint8_t>(i + 1);
  }
  input[254] = 0x00;

  std::vector<uint8_t> encoded(260, 0xAA);
  std::vector<uint8_t> decoded(260, 0xFF);

  size_t encoded_len = COBS::cobsEncode(input.data(), input.size(), encoded.data());
  ASSERT_EQ(encoded_len, 257u);
  EXPECT_EQ(encoded[0], 0xFF);
  EXPECT_EQ(encoded[255], 0x01);
  EXPECT_EQ(encoded[256], 0x01);
  for (size_t i = 0; i < encoded_len; ++i) {
    EXPECT_NE(encoded[i], 0x00);
  }

  size_t decoded_len = COBS::cobsDecode(encoded.data(), encoded_len, decoded.data());
  ASSERT_EQ(decoded_len, input.size());
  EXPECT_EQ(std::memcmp(decoded.data(), input.data(), input.size()), 0);
}

TEST_F(TestCOBS, testCOBSRoundTripMultiBlockAndMaxSize) {
  std::mt19937 rng(42);
  std::uniform_int_distribution<int> byte_dist(0, 255);

  const std::vector<size_t> lengths = {256, 508, 509, 510, 1024, 4096};
  for (size_t len : lengths) {
    // 1) All non-zero run spanning multiple 254-byte blocks
    std::vector<uint8_t> non_zero(len);
    for (size_t i = 0; i < len; ++i) {
      non_zero[i] = static_cast<uint8_t>((i % 254) + 1);
    }
    // +2 extra slack for the 254-multiple trailing write bug
    std::vector<uint8_t> encoded(len + (len / 254) + 4, 0x00);
    std::vector<uint8_t> decoded(len + 4, 0x00);

    size_t encoded_len = COBS::cobsEncode(non_zero.data(), non_zero.size(), encoded.data());
    ASSERT_LE(encoded_len, len + (len / 254) + 1) << "len=" << len;
    for (size_t i = 0; i < encoded_len; ++i) {
      EXPECT_NE(encoded[i], 0x00) << "len=" << len << " i=" << i;
    }
    size_t decoded_len = COBS::cobsDecode(encoded.data(), encoded_len, decoded.data());
    ASSERT_EQ(decoded_len, len) << "len=" << len;
    EXPECT_EQ(std::memcmp(decoded.data(), non_zero.data(), len), 0) << "len=" << len;

    // 2) Deterministic pseudo-random payload with embedded zeros
    std::vector<uint8_t> random_data(len);
    for (size_t i = 0; i < len; ++i) {
      random_data[i] = static_cast<uint8_t>(byte_dist(rng));
    }
    encoded_len = COBS::cobsEncode(random_data.data(), random_data.size(), encoded.data());
    ASSERT_LE(encoded_len, len + (len / 254) + 1) << "random len=" << len;
    for (size_t i = 0; i < encoded_len; ++i) {
      EXPECT_NE(encoded[i], 0x00) << "random len=" << len << " i=" << i;
    }
    decoded_len = COBS::cobsDecode(encoded.data(), encoded_len, decoded.data());
    ASSERT_EQ(decoded_len, len) << "random len=" << len;
    EXPECT_EQ(std::memcmp(decoded.data(), random_data.data(), len), 0) << "random len=" << len;
  }
}

TEST_F(TestCOBS, testCOBSDecodeEmptyAndDelimiterOnly) {
  uint8_t empty_buf[1] = {0x00};
  uint8_t decoded[4] = {0xAA, 0xAA, 0xAA, 0xAA};

  EXPECT_EQ(COBS::cobsDecode(empty_buf, 0, decoded), 0u);
  EXPECT_EQ(COBS::cobsDecode(empty_buf, 1, decoded), 0u);
  EXPECT_EQ(decoded[0], 0xAA);
}

TEST_F(TestCOBS, testCOBSDecodeStopsAtDelimiterCodeByte) {
  // Delimiter code byte (0x00) at a block boundary must stop decoding even when
  // additional bytes follow in the buffer (e.g. back-to-back framed packets).
  const uint8_t two_frames[] = {0x02, 'a', 0x00, 0x02, 'b'};
  uint8_t decoded[8] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};

  size_t decoded_len = COBS::cobsDecode(two_frames, sizeof(two_frames), decoded);
  ASSERT_EQ(decoded_len, 2u);
  EXPECT_EQ(decoded[0], 'a');
  EXPECT_EQ(decoded[1], 0x00);
  EXPECT_EQ(decoded[2], 0xAA);

  // Leading delimiter followed by more bytes must stop immediately with 0 decoded bytes.
  const uint8_t leading_delim[] = {0x00, 0x02, 'a'};
  uint8_t decoded2[4] = {0xBB, 0xBB, 0xBB, 0xBB};

  EXPECT_EQ(COBS::cobsDecode(leading_delim, sizeof(leading_delim), decoded2), 0u);
  EXPECT_EQ(decoded2[0], 0xBB);
}

TEST_F(TestCOBS, testCOBSDecodeTruncatedBlock) {
  // Code byte 0x0A claims 9 data bytes follow, but only 2 are provided.
  const uint8_t truncated[] = {0x0A, 'a', 'b'};
  uint8_t decoded[16] = {0};

  size_t decoded_len = COBS::cobsDecode(truncated, sizeof(truncated), decoded);
  ASSERT_EQ(decoded_len, 2u);
  EXPECT_EQ(decoded[0], 'a');
  EXPECT_EQ(decoded[1], 'b');
}

// Bug in src/cobs/cobs.cpp:58-68: cobsDecode doc comment states it stops decoding
// if a delimiter byte (0x00) is found, but a 0x00 inside a block is copied verbatim
// and decoding continues past it.
TEST_F(TestCOBS, DISABLED_testCOBSDecodeStopsAtEmbeddedDelimiter) {
  const uint8_t corrupted[] = {0x05, 'a', 0x00, 'b', 'c'};
  uint8_t decoded[8] = {0};

  size_t decoded_len = COBS::cobsDecode(corrupted, sizeof(corrupted), decoded);
  EXPECT_EQ(decoded_len, 1u);
  EXPECT_EQ(decoded[0], 'a');
}


int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
