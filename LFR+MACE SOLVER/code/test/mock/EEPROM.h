#pragma once
#include <array>
#include <cstdint>
struct MockEEPROM {
  std::array<uint8_t,1024> mem{};
  void update(unsigned i,uint8_t v){mem.at(i)=v;}
  uint8_t read(unsigned i){return mem.at(i);}
};
static MockEEPROM EEPROM;
