#include "panel_io.h"
#include "robot_constants.h"

PanelButton::PanelButton()
    : _pin(0), _activeLevel(LOW), _lastRawState(HIGH), _stableState(false),
      _latchedEdge(false), _lastDebounceMs(0) {}

void PanelButton::setup(uint8_t pin, uint8_t mode, bool activeLow) {
  _pin = pin;
  _activeLevel = activeLow ? LOW : HIGH;
  pinMode(_pin, mode);
  const bool raw = digitalRead(_pin);
  _lastRawState = raw;
  _stableState = (raw == _activeLevel);
  _latchedEdge = _stableState;
  _lastDebounceMs = millis();
}

void PanelButton::sample() {
  const bool raw = digitalRead(_pin);
  if (raw != _lastRawState) {
    _lastDebounceMs = millis();
    _lastRawState = raw;
  }

  if ((millis() - _lastDebounceMs) >= BUTTON_DEBOUNCE_MS) {
    _stableState = (raw == _activeLevel);
  }
}

bool PanelButton::pollPressedEdge() {
  sample();
  if (_stableState) {
    if (!_latchedEdge) {
      _latchedEdge = true;
      return true;
    }
  } else {
    _latchedEdge = false;
  }
  return false;
}

bool PanelButton::isActive() {
  sample();
  return _stableState;
}
