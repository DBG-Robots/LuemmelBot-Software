#pragma once

#include <string>

#include "sensor_msgs/msg/joy.hpp"

#include "JoystickInputHandler.h"

namespace edu
{

/**
 * Generic, configurable teleoperation input (replaces a hard coded joy -> twist node).
 * The mapping is a "controller profile" (teleop.* parameters) written by scripts/setup_controller.py.
 */
class TeleopInputHandler
{
public:
  /** An input that acts as a button: a real button, or an axis driven towards its "active" value. */
  struct Binding
  {
    std::string type = "none"; // none | button | axis
    int index        = -1;
    double rest      = 0.0; // axis value when untouched
    double active    = 1.0; // axis value when pushed to the max

    bool pressed(const sensor_msgs::msg::Joy& joy) const;
  };

  struct Profile
  {
    double deadzone       = 0.05;
    double scaleLinear    = 1.0; // fraction of vMax
    double scaleAngular   = 1.0; // fraction of omegaMax
    int driveAxis         = -1;
    double driveSign      = 1.0; // axis value * sign > 0 => forward
    int steerAxis         = -1;
    double steerSign      = 1.0; // axis value * sign > 0 => turn left
    Binding enable;               // see enableMode
    std::string enableMode = "toggle"; // toggle: each press flips enable / disable | switch: active = on, rest = off
    std::string modeType  = "none"; // none | toggle | switch
    Binding modeToggle;             // modeType == toggle: each press flips forward <-> reverse
    int switchAxis        = -1;     // modeType == switch: nearest recorded position wins
    double swForward      = -1.0;
    double swNeutral      = 0.0;
    double swReverse      = 1.0;
    bool swHasNeutral     = false;  // neutral = stand still, motors stay enabled
    bool reverseInvertsSteer = false;
  };

  TeleopInputHandler(const Profile& profile, double vMax, double omegaMax);

  JoystickInputHandler::Result process(const sensor_msgs::msg::Joy::SharedPtr& joy, bool robotEnabled);

private:
  enum class Mode
  {
    Forward,
    Reverse,
    Neutral
  };

  Mode currentMode(const sensor_msgs::msg::Joy& joy);

  const Profile _p;
  const double _vMax;
  const double _omegaMax;

  bool _enablePrev       = false;
  bool _modeTogglePrev   = false;
  bool _toggleReverse    = false;
  bool _first            = true;
};

} // namespace edu
