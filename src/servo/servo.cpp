#include "servo.h"

Servo::Servo()
{
}

ServoState Servo::GetState() const
{
  return _state;
}

uint16_t Servo::GetPulseWidth() const
{
  return _pulseWidth;
}

void Servo::Set(uint16_t closedDuration, uint8_t openedDuration, uint8_t openedAngle, uint8_t offsetAngle)
{
  _closedDuration = closedDuration;
  _openedDuration = openedDuration;
  _openedAngle = openedAngle;
  _closedAngle = offsetAngle;
}

void Servo::Update()
{
  _currentTimeMs = millis();

  auto deltaTime = (_currentTimeMs - _previousTimeMs) / static_cast<float>(math::msCountInSec);

  if ((deltaTime < 1.0f / SERVO_UPDATE_FREQUENCY) || (_state == ServoState::UNKNOWN))
  {
    return;
  }

  _previousTimeMs = _currentTimeMs;

  if (_state == ServoState::MOVE)
  {
    _pulseWidth = static_cast<uint16_t>(math::map_to_range_with_clamp(_currentAngle, 0, SERVO_MAX_ANGLE, SERVO_MIN_PULSE, SERVO_MAX_PULSE));
    _currentAngle += _angularSpeed * deltaTime;
    _currentAngle = math::clamp(_currentAngle, _closedAngle, _openedAngle);

    if (_currentTimeMs >= _nextMoveTimeMs)
    {
      _state = (_targetAngle == _openedAngle) ? ServoState::OPEN : ServoState::CLOSED;
    }
  }

#if ENABLE_REMOTE_LOGS && SERVO_LOGS
  Serial.print(" t: ");
  Serial.print(_currentTimeMs);
  Serial.print(" dt: ");
  Serial.print(deltaTime, 5);
  Serial.print(" as: ");
  Serial.print(_angularSpeed, 5);
  Serial.print(" s: ");
  Serial.print(uint8_t(_state));
  Serial.print(" ca: ");
  Serial.print(_currentAngle);
  Serial.print(" ta: ");
  Serial.print(_targetAngle);
  Serial.print(" p: ");
  Serial.print(_pulseWidth);
  Serial.print(" nt: ");
  Serial.print(_nextToggleTimeMs);
  Serial.print(" nm: ");
  Serial.print(_nextMoveTimeMs);
  Serial.println();
  Serial.flush();
#endif
}

void Servo::Toggle()
{
  if (_state == ServoState::CLOSED)
  {
    Open();
  }
  if (_state == ServoState::OPEN)
  {
    Close();
  }
}

void Servo::Autotoggle()
{
  if (_state == ServoState::CLOSED && _nextToggleTimeMs < _currentTimeMs && _openedDuration > 0)
  {
    Toggle();
    _nextToggleTimeMs = _currentTimeMs + _openedDuration * 1000UL * 60UL;
  }

  if (_state == ServoState::OPEN && _nextToggleTimeMs < _currentTimeMs && _closedDuration > 0)
  {
    Toggle();
    _nextToggleTimeMs = _currentTimeMs + _closedDuration * 1000UL * 60UL;
  }
}

void Servo::Open()
{
  if (_state == ServoState::MOVE)
  {
    return;
  }

  _targetAngle = _openedAngle;

  OnMove();
}

void Servo::Close()
{
  if (_state == ServoState::MOVE)
  {
    return;
  }

  _targetAngle = _closedAngle;

  OnMove();
}

void Servo::OnMove()
{
  _angularSpeed = (_targetAngle - _currentAngle) / SERVO_TRANSITION_DURATION_S;
  _state = ServoState::MOVE;
  _nextMoveTimeMs = millis() + math::msCountInSec * SERVO_TRANSITION_DURATION_S;
}
