#ifndef SERVO_H
#define SERVO_H

#include <Arduino.h>
#include <GyverTimers.h>
#include "Configuration.h"
#include "math/math_extensions.h"

enum class ServoState : uint8_t
{
  UNKNOWN = 0,
  CLOSED,
  MOVE,
  OPEN,
};

class Servo
{
private:
  unsigned long _currentTimeMs = 0;
  unsigned long _previousTimeMs = 0;

  unsigned long _nextToggleTimeMs = 0;
  unsigned long _nextMoveTimeMs = 0;

  uint16_t _openedDuration = 0;
  uint16_t _closedDuration = 0;

  uint8_t _closedAngle = 0;
  uint8_t _openedAngle = 0;
  uint8_t _targetAngle = 0;

  float _currentAngle = 0;
  float _angularSpeed = 0;

  uint16_t _pulseWidth = 0;

  ServoState _state = ServoState::UNKNOWN;

public:
  Servo();

  ServoState GetState() const;

  uint16_t GetPulseWidth() const;

  void Set(uint16_t closedDuration, uint8_t openedDuration, uint8_t openedAngle, uint8_t offsetAngle);

  void Update();

  void Toggle();

  void Autotoggle();

  void Open();

  void Close();

  void OnMove();
};

#endif // SERVO_H
