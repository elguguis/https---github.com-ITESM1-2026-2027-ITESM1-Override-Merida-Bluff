#include "setup.h"
#include "pros/abstract_motor.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"
#include "pros/rotation.hpp"

pros::MotorGroup Elevator({12,-13}, pros::v5::MotorGears::green, pros::v5::MotorEncoderUnits::degrees);

pros::Motor Gripper(-15,pros::v5::MotorGears::green, pros::v5::MotorEncoderUnits::degrees);

pros::Motor GripperPivot(-14, pros::v5::MotorGears::green, pros::v5::MotorEncoderUnits::degrees);

pros::Motor Hopper(11, pros::v5::MotorGears::green, pros::v5::MotorEncoderUnits::degrees);
