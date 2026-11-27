#include "myFunctions.h"
#include "pros/misc.h"
#include "pros/rtos.hpp"
#include "setup.h"
#include <algorithm>
#include <cmath>
#include <tuple>

void intake(int hopper_speed, float gripper_speed){
    Hopper.move_velocity(hopper_speed);
    Gripper.move_velocity(gripper_speed);
}

void gripper_pivot(float degrees){
    GripperPivot.move_absolute((3*degrees), 90); 
}

void place_pin(void){
    gripper_pivot(-90);
    pros::delay(500);
    Gripper.move_velocity(100);
}