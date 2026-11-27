#include "main.h"
#include "lightninglib/TankChassis.h"
#include "pros/rtos.hpp"
#include "setup.h"


//Chassis declaration
//Chassis declaration, for Odometry with a one tracking wheel using ADI, ENCODER 
lightning::TankChassis my_chassis( 
 //Odometry configuration
lightning::tank_odom_e_t::ROTATION_TWO_ODOM,
//Declaration of drivetrain motors
{1,-2,3,-4}, //Left side ports (using a negative number will reverse it!)
{-5,6,-7,8},    //Right side ports (using a negative number will reverse it!)
16,   //IMU port 
pros::E_MOTOR_GEAR_600, //Which motor cartride are you using, blue,red,green? 
3.25, //Wheel Diameter in inches
1.66666, //what is the gear ratio (Is the result of Driven/Driving, Drive:Driving)
-10, //Forward ADI ENCODER PORTS (using a negative number will reverse it!), setting -1,-1 would cancel the tracker!
2, //Forward tracking wheel  diameter in inches
0.400, //Distance that exist between the forward tracker and the robot rotation center in inches.
9,//SIDEWAYS ADI ENCODER PORTS (using a negative number will reverse it!), setting -1,-1 would cancel the tracker!
2, //Sideways tracking wheel  diameter in inches
1.9); //Forward tracking wheel  diameter in inches

/*Odometry function 
This function is dedicated to make the math for your odometry system. 
WARNING: If you have and want odometry, dont delete the function. 
NOTE: if your odometry configuration is "NO_ODOM" you can erase the function. 
*/

void init_odom(void*){
  my_chassis.track_pose();
  pros::delay(10);
}


void init_track(void*) {
  static char buffer_x[32];
    static char buffer_y[32];
    static char buffer_theta[32];
 while (1) {
    
    if (my_chassis.get_odometry_configuration() != lightning::NO_ODOM) {

      snprintf(buffer_x, 32, "X: %.4f", my_chassis.get_x());
      snprintf(buffer_y, 32, "Y: %.4f", my_chassis.get_y());
      snprintf(buffer_theta, 32, "Theta: %.4f", my_chassis.get_orientation());

      pros::lcd::set_text(2, buffer_x);
      pros::lcd::set_text(3, buffer_y);
      pros::lcd::set_text(4, buffer_theta);
      pros::delay(10);
    }

    else {
      snprintf(buffer_theta, 32, "Theta: %.4f", my_chassis.get_orientation());
      pros::delay(10);
    }
  }
}


void initialize() {
  pros::lcd::initialize(); 
  pros::lcd::set_text(1, "Lightning");
  GripperPivot.set_zero_position(GripperPivot.get_position());
  //If the user has odometry...
  if(!(my_chassis.get_odometry_configuration()==lightning::NO_ODOM)){
    /*
    Restarting the encoders and IMU,
    It s recommended to use a 3000 milliseconds delay. 
    */
    my_chassis.reset_odometry(); 
    pros::delay(3000); 
    //Setting the initial pose of your robot
    my_chassis.set_coordinates(0_in, 0_in, 0_deg);  
    pros::delay(100); 
  }
  
  //If the user has not odometry...
  else{
     /*
    Restarting the IMU,
    It s recommended to use a 3000 milliseconds delay. 
    */
    my_chassis.reset_IMU(); 
    pros::delay(3000);
    my_chassis.tare_motors_position(); 
    pros::delay(100); 
    //Setting the initial orientation
    my_chassis.set_orientation(0_deg);
  }

}


void disabled() {}


void competition_initialize() {



}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */

lightning::TaskManager AUTON_TASKS; //YOU CAN USE THIS MANAGER TO CREATE AND MANAGE TASK DURIN THE AUTONOMOUS PERIOD
void autonomous() {
  //This task would run your odometry system and printing the coordinates and orientation.
  //However, if you dont have an odometry system, the task will print the current orientation.  
  AUTON_TASKS.start_task("PRINT", init_track);
  AUTON_TASKS.start_task("INIT_ODOM", init_odom);

lightning::Path my_path1 {{my_chassis.get_x(),
        0},
        {my_chassis.get_y(),27
        }, false, 2};
        
//lightning::Path my_path2 { {} }

/*
  lightning::Path my_path {{my_chassis.get_x(),0,21.35, 41.675, 50.67, 58.7 },{my_chassis.get_y(),14,38.0855, 53.9262, 61.67, 64.67 },false,2};
*/
  my_path1.upgrade();
  pros::lcd::set_text(5, "Elguguis");
  my_path1.set_max_lineal_velocity(6.7);
  my_path1.make_calcs(3);
  pros::delay(20);

  float limit_integral = 35 / .00350;
  my_chassis.set_swing_constants(2.467, 0.0035, 0.167, 580.00000067, 1, limit_integral, 300);
  my_chassis.set_swing_exit_conditions(.5, 100, 2500);

  my_chassis.set_drive_constants(6.67, 0.0035, 0.67, 580.00000067, 1, limit_integral, 300);
  my_chassis.set_drive_exit_conditions(.5, 100, 2500);

  my_chassis.set_turn_constants(1.27267, 0.0035, 0.76767, 580.00000067, 1, limit_integral, 300);
  my_chassis.set_turn_exit_conditions(.5, 150, 1000);


  //hacer el pivote que no se mueva pq si no baila mucho
  GripperPivot.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  GripperPivot.move_velocity(0);
  GripperPivot.set_zero_position(GripperPivot.get_position());

  //lo demas del autonomo
  gripper_pivot(0);
  my_chassis.follow_path(my_path1, 14);
  my_chassis.turn_absolute(90_deg);
  pros::delay(100);
  gripper_pivot(90);
  pros::delay(100);
  my_chassis.drive_distance(16_in,0_deg);
  pros::delay(670);
  Gripper.move_velocity(85);
  my_chassis.get_current_index();

  //AUTONOMOUS CODE HERE
//  gripper_pivot(-90);
  //my_chassis.swing_turn_absolute(lightning::RIGHT_SWING, 64_deg, 0 );
  //my_chassis.drive_distance(13_in,0_deg);
  //place_pin();
  //pros::lcd::set_text(3, "Elguguis");

};
/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
  pros::Controller master(pros::E_CONTROLLER_MASTER);
  std::cout<<lightning::util::SD_CARD_ACTIVE; 

  while (true) {
    my_chassis.arcade(master,lightning::E_TANK_OP_ARCADE_RIGHT);  //DRIVING ROBOT IN ARCADE MODE 
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
      intake(600,100.67);
      gripper_pivot(-30);//no poner en else if, porque si no se va a quedar en 0 grados y no va a poder agarrar el cubo
    }
    else if(!master.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
      intake(0,0.0);
    }

    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_A)){
      gripper_pivot(90);
    }
    pros::delay(100); 

    
  
  }
}
