#pragma once

#include <Arduino.h>
#include <stdint.h>

class PanelButton {
public:
  PanelButton();

  void setup(uint8_t pin, uint8_t mode = INPUT_PULLUP, bool activeLow = true);

  /** @brief Mengembalikan true hanya satu kali saat tombol baru ditekan (debounced edge). */
  bool pollPressedEdge();

  /** @brief Mengembalikan level fisik tombol setelah debounce (untuk E-Stop level-triggered). */
  bool isActive();

private:
  void sample();

  uint8_t _pin;
  int _activeLevel;
  bool _lastRawState;
  bool _stableState;
  bool _latchedEdge;
  unsigned long _lastDebounceMs;
};
