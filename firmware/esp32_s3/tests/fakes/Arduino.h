#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <vector>

class FakeSerialClass {
 public:
  void begin(uint32_t) {}
  int available() const { return static_cast<int>(input.size() - inputOffset); }
  int read() {
    return inputOffset < input.size() ? input[inputOffset++] : -1;
  }
  int availableForWrite() const { return 64; }
  size_t write(const uint8_t *bytes, size_t count) {
    output.insert(output.end(), bytes, bytes + count);
    return count;
  }
  void feed(const uint8_t *bytes, size_t count) {
    input.insert(input.end(), bytes, bytes + count);
  }

  std::vector<uint8_t> input;
  size_t inputOffset = 0;
  std::vector<uint8_t> output;
};

extern FakeSerialClass Serial;
uint32_t millis();
uint32_t micros();

template <typename T, typename L, typename H>
T constrain(T value, L low, H high) {
  if (value < low) return static_cast<T>(low);
  if (value > high) return static_cast<T>(high);
  return value;
}

#ifndef min
#define min(a, b) ((a) < (b) ? (a) : (b))
#endif
