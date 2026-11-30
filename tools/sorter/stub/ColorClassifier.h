#pragma once
#include <Arduino.h>
#include "ColorMath.h"
class ColorClassifier {
 public:
  ColorClassifier() {}
  ColorClassifier(uint8_t, uint8_t, uint32_t) {}
  bool begin() { return ok; }
  bool setModel(const colormath::Model&, bool, const char*) { return true; }
  const char* modelSource() const { return "x"; }
  bool ok = true, model = true;
  bool sensorOk() const { return ok; }
  bool hasModel() const { return model; }
};
