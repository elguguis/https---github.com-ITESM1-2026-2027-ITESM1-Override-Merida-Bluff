#pragma once
#include "myFunctions.h"
#include "pros/motors.hpp"
#include "pros/motor_group.hpp"
#include "pros/imu.hpp"
#include "pros/adi.hpp"
#include "pros/rotation.hpp"

#define ELEVATOR_CONVERSION_FACTOR 1.75

#define WHEEL_DIAMETER 3.25

#define PI 3.141592653589793

#define wheelCircumference (WHEEL_DIAMETER * PI)

extern pros::MotorGroup Elevator;

extern pros::Motor Gripper;

extern pros::Motor GripperPivot;

extern pros::Motor Hopper;



