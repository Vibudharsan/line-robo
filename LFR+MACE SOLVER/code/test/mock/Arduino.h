#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
constexpr uint8_t A0=14,A1=15,A2=16,A3=17,A4=18,A5=19,A6=20,A7=21;
constexpr int OUTPUT=1, INPUT_PULLUP=2, HIGH=1, LOW=0, LED_BUILTIN=13;
struct __FlashStringHelper {};
#define F(x) reinterpret_cast<const __FlashStringHelper *>(x)
template<typename T> T constrain(T x,T lo,T hi){return std::min(hi,std::max(lo,x));}
struct Console {
  void begin(int){}
  int available(){return 0;}
  int availableForWrite(){return 63;}
  int read(){return -1;}
  template<typename T> void print(T){}
  template<typename T> void println(T){}
};
static Console Serial;
static int digital[24],pwm[24],adc[24];
static uint32_t clockMs=0;
inline uint32_t millis(){return clockMs;}
using std::max; using std::min;
inline void pinMode(int pin,int mode){if(mode==INPUT_PULLUP)digital[pin]=HIGH;}
inline int digitalRead(int pin){return digital[pin];}
inline int analogRead(int pin){return adc[pin];}
inline void digitalWrite(int pin,int value){digital[pin]=value;}
inline void analogWrite(int pin,int value){pwm[pin]=value;}
