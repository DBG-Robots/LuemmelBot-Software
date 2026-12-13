#include "TeleopInputHandler.h"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace edu
{

bool TeleopInputHandler::Binding::pressed(const sensor_msgs::msg::Joy& joy) const
{
  if (index < 0)
    return false;
  const auto i = static_cast<size_t>(index);
  if (type == "button")
    return i < joy.buttons.size() && joy.buttons[i] != 0;
  if (type == "axis")
  {
    if (i >= joy.axes.size())
      return false;
    const double v = joy.axes[i];
    // pressed when clearly closer to the active end than to the rest position
    return std::fabs(active - rest) > 0.2 && std::fabs(v - active) < std::fabs(v - rest);
  }
  return false;
}

TeleopInputHandler::TeleopInputHandler(const Profile& profile, double vMax, double omegaMax)
  : _p(profile)
  , _vMax(vMax)
  , _omegaMax(omegaMax)
{
  std::cout << "--- Teleop controller profile ---" << std::endl
            << "   drive axis " << _p.driveAxis << " (sign " << _p.driveSign << "), steer axis " << _p.steerAxis
            << " (sign " << _p.steerSign << ")" << std::endl
            << "   enable: " << _p.enable.type << " " << _p.enable.index << " (" << _p.enableMode << "), mode: " << _p.modeType
            << std::endl
            << "   vMax " << _vMax * _p.scaleLinear << " m/s, omegaMax " << _omegaMax * _p.scaleAngular << " rad/s"
            << std::endl;
}

TeleopInputHandler::Mode TeleopInputHandler::currentMode(const sensor_msgs::msg::Joy& joy)
{
  if (_p.modeType == "toggle")
  {
    const bool pressed = _p.modeToggle.pressed(joy);
    if (pressed && !_modeTogglePrev && !_first)
      _toggleReverse = !_toggleReverse;
    _modeTogglePrev = pressed;
    return _toggleReverse ? Mode::Reverse : Mode::Forward;
  }
  if (_p.modeType == "switch" && _p.switchAxis >= 0 && static_cast<size_t>(_p.switchAxis) < joy.axes.size())
  {
    const double v   = joy.axes[static_cast<size_t>(_p.switchAxis)];
    double best      = std::fabs(v - _p.swForward);
    Mode mode        = Mode::Forward;
    if (std::fabs(v - _p.swReverse) < best)
    {
      best = std::fabs(v - _p.swReverse);
      mode = Mode::Reverse;
    }
    if (_p.swHasNeutral && std::fabs(v - _p.swNeutral) < best)
      mode = Mode::Neutral;
    return mode;
  }
  return Mode::Forward;
}

JoystickInputHandler::Result TeleopInputHandler::process(const sensor_msgs::msg::Joy::SharedPtr& joy, bool robotEnabled)
{
  JoystickInputHandler::Result result;

  const Mode mode = currentMode(*joy);

  const bool enablePressed = _p.enable.pressed(*joy);
  const bool enableEdge    = enablePressed && !_enablePrev && !_first;
  const bool releaseEdge   = !enablePressed && _enablePrev && !_first;
  _enablePrev              = enablePressed;

  _first = false;

  const bool enableIsSwitch = _p.enableMode == "switch";
  if (enableIsSwitch)
  {
    // The off position always means off. robotEnabled is only true when all controllers are on, so a flip to off
    // has to disable regardless, in case only some of them are still running.
    // On needs a fresh flip, so the motors never start by themselves (driver start, after dropping out).
    if (enableEdge)
      result.requestEnable = true;
    else if (!enablePressed && (robotEnabled || releaseEdge))
      result.requestDisable = true;
  }

  if (mode == Mode::Neutral)
  {
    // stand still but stay enabled, so changing direction through neutral needs no new enable.
    // A toggle control can still turn the motors off here, but never on.
    if (!enableIsSwitch && enableEdge && robotEnabled)
      result.requestDisable = true;
    return result;
  }

  auto axis = [&](int idx, double sign) -> double
  {
    if (idx < 0 || static_cast<size_t>(idx) >= joy->axes.size())
      return 0.0;
    double v = joy->axes[static_cast<size_t>(idx)] * sign;
    if (std::fabs(v) < _p.deadzone)
      return 0.0;
    // rescale so that the output starts at 0 after the deadzone
    return std::copysign((std::fabs(v) - _p.deadzone) / (1.0 - _p.deadzone), v);
  };

  const double dir      = (mode == Mode::Reverse) ? -1.0 : 1.0;
  const double steerDir = _p.reverseInvertsSteer ? dir : 1.0;

  result.command.vFwd  = dir * axis(_p.driveAxis, _p.driveSign) * _vMax * _p.scaleLinear;
  result.command.omega = steerDir * axis(_p.steerAxis, _p.steerSign) * _omegaMax * _p.scaleAngular;

  if (!enableIsSwitch && enableEdge)
  {
    if (robotEnabled)
      result.requestDisable = true;
    else
      result.requestEnable = true;
  }
  return result;
}

} // namespace edu
