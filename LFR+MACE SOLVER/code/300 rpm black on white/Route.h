#pragma once
#include <stdint.h>

// Clockwise quarter turns relative to the incoming heading.
enum Turn : uint8_t { Straight, Right, Back, Left };
struct Route {
  static const uint8_t capacity = 192;
  uint8_t length = 0;
  uint8_t packed[(capacity+3)/4] = {};
  Turn at(uint8_t index) const {
    uint8_t shift = (index % 4) * 2;
    return Turn((packed[index/4] >> shift) & 3);
  }
  void set(uint8_t index, Turn move) {
    uint8_t shift = (index % 4) * 2;
    uint8_t &slot = packed[index/4];
    slot = (slot & ~(3U << shift)) | (uint8_t(move) << shift);
  }
  bool append(Turn move) {
    // Replace X, Back, Y by their net rotation at the same junction.
    if (length >= 2 && at(length-1) == Back) {
      set(length-2, Turn((at(length-2) + Back + move) % 4));
      --length;
      return true;
    }
    if (length == capacity) return false;
    set(length++, move);
    return true;
  }
};
static_assert(sizeof(Route)==49, "Persisted route layout must match the EEPROM format");
