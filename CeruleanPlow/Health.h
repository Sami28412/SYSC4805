// Health.h — common error codes and reading wrapper used by every handler (R13).
// Rule: an invalid reading must never be reported as "nothing there".
#pragma once
#include <stdint.h>

enum class Err : uint8_t {
  OK = 0,
  NOT_INIT,      // begin() not called / init failed
  I2C_FAIL,      // NACK or short read
  WRONG_ID,      // WHO_AM_I mismatch
  TIMEOUT,       // no fresh data within the allowed age
  OUT_OF_RANGE,  // value outside physical limits
  NO_ECHO,       // ultrasonic: echo line never rose
  BAD_ARG,       // invalid command
  STUCK,         // digital input stuck in one state
};

inline const char* errStr(Err e) {
  switch (e) {
    case Err::OK: return "OK";
    case Err::NOT_INIT: return "NOT_INIT";
    case Err::I2C_FAIL: return "I2C_FAIL";
    case Err::WRONG_ID: return "WRONG_ID";
    case Err::TIMEOUT: return "TIMEOUT";
    case Err::OUT_OF_RANGE: return "OUT_OF_RANGE";
    case Err::NO_ECHO: return "NO_ECHO";
    case Err::BAD_ARG: return "BAD_ARG";
    case Err::STUCK: return "STUCK";
  }
  return "?";
}

template <typename T>
struct Reading {
  T value{};
  Err err = Err::NOT_INIT;
  uint32_t tMs = 0;  // millis() when value was produced
  bool ok() const { return err == Err::OK; }
};
