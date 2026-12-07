#pragma once

// Test-only stand-ins for the I2C kernel interface. ioctl(I2C_SLAVE) is interposed (the
// definition in the test executable takes precedence over libc's) so a regular file can play
// the role of /dev/i2c-N: each PCF8575::poll() reads 2 bytes then writes 2 bytes, so a file laid
// out as [in_lo, in_hi, out_lo, out_hi] * N replays recorded inputs and captures the outputs.

#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace fake_i2c
{

inline int & slaveCalls() {static int n = 0; return n;}
inline long & lastSlaveAddress() {static long a = -1; return a;}
inline bool & failSlave() {static bool f = false; return f;}

inline void reset()
{
  slaveCalls() = 0;
  lastSlaveAddress() = -1;
  failSlave() = false;
}

// One poll slot: recorded 16-bit input followed by a placeholder for the 16-bit output.
inline std::vector<uint8_t> recordedInputs(const std::vector<uint16_t> & inputs)
{
  std::vector<uint8_t> bytes;
  for (uint16_t in : inputs) {
    bytes.push_back(in & 0xFF);
    bytes.push_back(in >> 8);
    bytes.push_back(0xEE);
    bytes.push_back(0xEE);
  }
  return bytes;
}

class TempBus
{
public:
  explicit TempBus(const std::vector<uint8_t> & bytes)
  {
    char tmpl[] = "/tmp/fake_i2c_XXXXXX";
    int fd = mkstemp(tmpl);
    if (fd < 0) {
      std::perror("mkstemp");
      std::abort();
    }
    if (!bytes.empty() && ::write(fd, bytes.data(), bytes.size()) != (ssize_t)bytes.size()) {
      std::perror("write");
      std::abort();
    }
    ::close(fd);
    path_ = tmpl;
  }
  ~TempBus() {::unlink(path_.c_str());}

  const std::string & path() const {return path_;}

  std::vector<uint8_t> contents() const
  {
    std::ifstream f(path_, std::ios::binary);
    return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {});
  }

  // 16-bit output written by the n-th poll (0-based).
  uint16_t writtenOutput(size_t poll_index) const
  {
    auto c = contents();
    size_t i = poll_index * 4 + 2;
    if (c.size() < i + 2) {
      return 0xDEAD;
    }
    return static_cast<uint16_t>(c[i] | (c[i + 1] << 8));
  }

private:
  std::string path_;
};

}  // namespace fake_i2c

extern "C" int ioctl(int fd, unsigned long request, ...) noexcept
{
  va_list ap;
  va_start(ap, request);
  void * arg = va_arg(ap, void *);
  va_end(ap);
  if (request == I2C_SLAVE) {
    fake_i2c::slaveCalls()++;
    fake_i2c::lastSlaveAddress() = reinterpret_cast<long>(arg);
    if (fake_i2c::failSlave()) {
      errno = ENXIO;
      return -1;
    }
    return 0;
  }
  return static_cast<int>(syscall(SYS_ioctl, fd, request, arg));
}
