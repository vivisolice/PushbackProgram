#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples
inline  pros::Motor intake (11);
inline pros::Motor ramp (12);
inline pros::Motor flipper (13);
// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');
inline pros::adi::Pneumatics tongue('A',false);
inline pros::adi::Pneumatics wing ('B', false);