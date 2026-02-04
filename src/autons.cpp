#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(10.0, 0.0, 100.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}


// drive amount less than 12 equals false, over 12 equals true
// . . .
// Make your own autonomous functions here!
// . . . .

void AWPfromSkillsRight(){ //AWP used for Battle of the Bridge, code from newSkillsAuton
  chassis.drive_imu_reset();

  chassis.pid_drive_set(28, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);
  intake.move(127);

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  //take out all balls from right tube
  ramp.move(78);
  pros::delay(1750);
  intake.move(0);

  chassis.pid_drive_set(-28, DRIVE_SPEED, true);
  chassis.pid_wait();   //score all 3 balls into right long goal

  ramp.move(127);
  flipper.move(127);
  pros::delay(5000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);
  tongue.set(false);
}

void AWPfromSkillsLeft(){ //AWP used for Battle of the Bridge, code from newSkillsAuton
  chassis.drive_imu_reset();

  chassis.pid_drive_set(28, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);
  intake.move(127);

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  //take out all balls from right tube
  ramp.move(78);
  pros::delay(1750);
  intake.move(0);

  chassis.pid_drive_set(-28, DRIVE_SPEED, true);
  chassis.pid_wait();   //score all 3 balls into right long goal

  ramp.move(127);
  flipper.move(127);
  pros::delay(5000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);
  tongue.set(false);
}

void newSkillsAuton(){
  //ALL DRIVE VALUES NEED TO BE ADJUSTED
  chassis.drive_imu_reset();

  chassis.pid_drive_set(28, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);
  intake.move(127);

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  //take out all balls from right tube
  ramp.move(63);
  pros::delay(3000);
  chassis.pid_drive_set(-1, DRIVE_SPEED, true);
  chassis.pid_wait();
  chassis.pid_drive_set(1, DRIVE_SPEED, true);
  pros::delay(3000);
  ramp.move(0);

  chassis.pid_drive_set(-28, DRIVE_SPEED, true);
  chassis.pid_wait();   //score all 3 balls into right long goal
  ramp.move(127);
  flipper.move(127);
  pros::delay(9000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);

  tongue.set(false);
  chassis.pid_drive_set(2, 40, true);

  chassis.pid_drive_set(17, DRIVE_SPEED, false);
  chassis.pid_wait();

  chassis.pid_turn_set(180, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(87, DRIVE_SPEED, true);  //go to other side for next tube to empty
  chassis.pid_wait();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);
  pros::delay(500);

  chassis.pid_drive_set(30, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);  //get all balls from left tube, emptying it out
  ramp.move(64);
  pros::delay(3000);
  chassis.pid_drive_set(-1, DRIVE_SPEED, true);
  chassis.pid_wait();
  chassis.pid_drive_set(1, DRIVE_SPEED, true);
  pros::delay(3000);
  ramp.move(0);

  chassis.pid_drive_set(-28, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);  //score all balls into left long goal, no control zone points though.
  ramp.move(127);
  flipper.move(127);
  pros::delay(6000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);

  tongue.set(false);

  chassis.pid_drive_set(24, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(10, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(32, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(0, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(30, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(10, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(25, DRIVE_SPEED, true);
  chassis.pid_wait();

  //Clear parking zone and park, finish with around 34-37 points)
  
  /*
  intake.move(127);
  ramp.move(127);
  pros::delay(6000);
  intake.move(0);
  ramp.move(0);

  //pick up balls, then push out the three blue balls from the back
  //may need to turn the other way when pushing balls out so they dont get in the way of the path

  chassis.pid_drive_set(-20, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);
  pros::delay(2500);
  intake.move(0);
  ramp.move(0);

  chassis.pid_drive_set(50, DRIVE_SPEED, true); //96 if going to the other tube
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(36, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(135, TURN_SPEED);
  chassis.pid_wait();

  //drop off balls into goal, THIS IS A LOWER CENTER GOAL ZONE

  chassis.drive_imu_reset();

  chassis.pid_turn_set(45, TURN_SPEED);
  chassis.pid_wait();
  
  chassis.pid_drive_set(36, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(46, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(17, DRIVE_SPEED, true);
  chassis.pid_wait();

  //pick up balls(3 if possible)

  chassis.drive_imu_reset();

  chassis.pid_turn_set(180, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(17, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-45, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(34, DRIVE_SPEED, true);
  chassis.pid_wait();

  //grab red ball that SHOULD be in front of bot

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-45, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(7, DRIVE_SPEED, false);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(135, TURN_SPEED); //angle value needs to be adjusted
  chassis.pid_wait();

  chassis.pid_drive_set(10, DRIVE_SPEED, false);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(135, TURN_SPEED);
  chassis.pid_wait();

  //atp bot back should face center goal, put balls into goal

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-45, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(24, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(76, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(42, DRIVE_SPEED, true);
  chassis.pid_wait();

  //PARK, end of auton */

}



void newrightAWP(){
  
  //the robot starts at an angle?, the back on the very corner of the red goal zone
  chassis.drive_imu_reset();

  intake.move(127);
  ramp.move(63);

  chassis.pid_drive_set(10, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(10, 45, false);
  chassis.pid_wait();

  tongue.set(true);

  chassis.pid_drive_set(9, 45, false);
  chassis.pid_wait();

  pros::delay(2000);

  intake.move(0);
  ramp.move(0);
  tongue.set(false);

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(13, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(-127);
  ramp.move(-127);
  pros::delay(4000);
  intake.move(0);
  ramp.move(0); //score 4 balls into lower center goal

  chassis.pid_drive_set(-47.5, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();
  
  chassis.pid_turn_set(-135, TURN_SPEED);
  chassis.pid_wait(); //align with right tube

  tongue.set(true);
  intake.move(127);

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  ramp.move(127);
  pros::delay(2500);
  ramp.move(0);  //get 3 red balls from within the right tube

  chassis.pid_drive_set(-27.5, DRIVE_SPEED, true);
  chassis.pid_wait();

  ramp.move(127);
  flipper.move(127);
  pros::delay(5000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);  //score into long goal

  tongue.set(false);

  //finish, end of 15 second autonomous period. No longer getting 8th ball, too complicated and not enough time

}

void newleftAWP(){

  chassis.drive_imu_reset();

  intake.move(127);
  ramp.move(127);

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-45, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(10, 85, false);
  chassis.pid_wait();    //get the 3 balls in the middle area

  pros::delay(500);

  intake.move(0);
  ramp.move(0);

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);   //align back of robot with high center goal
  chassis.pid_wait();

  chassis.pid_drive_set(-15, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);
  flipper.move(-127);
  pros::delay(2500);
  intake.move(0);
  ramp.move(0); 
  flipper.move(0);    //score 4 balls into lower center goal

  chassis.pid_drive_set(38, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-45, TURN_SPEED);  //align with left tube
  chassis.pid_wait();

  tongue.set(true);
  intake.move(127);

  chassis.pid_drive_set(20, DRIVE_SPEED, true);
  chassis.pid_wait();

  ramp.move(63);
  pros::delay(2500);
  ramp.move(0);  //get all 6 balls from within the left tube

  chassis.pid_drive_set(-28, DRIVE_SPEED, true);
  chassis.pid_wait();

  ramp.move(127);
  flipper.move(127);
  pros::delay(6000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);  //score into long goal

  tongue.set(false);

  //finish, end of 15 second autonomous period.
}

void autonomousSKills(){

  chassis.drive_imu_reset();

  chassis.pid_drive_set(37, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);

  intake.move(127);
  ramp.move(127);

  chassis.pid_drive_set(35, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);
  
  pros::delay(6000);

  ramp.move(0);
  intake.move(0); 

  tongue.set(false);

  chassis.pid_drive_set(-28, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127); 
  ramp.move(127);
  flipper.move(127);//score balls into long goal

  pros::delay(7000);

  ramp.move(0);
  flipper.move(0);
  intake.move(0);//stop motor, at this point the robots back is facing the long goal zone

  chassis.pid_drive_set(12, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-180, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(85, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(90, TURN_SPEED);

  tongue.set(true);

  intake.move(127);
  ramp.move(127);

  chassis.pid_drive_set(35, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-5, 130, false);
  chassis.pid_wait();
  chassis.pid_drive_set(10, 130, false);
  chassis.pid_wait();

  chassis.pid_drive_set(-5, 130, false);
  chassis.pid_wait();
  chassis.pid_drive_set(10, 130, false);
  chassis.pid_wait();

  pros::delay(800);

  intake.move(0);
  ramp.move(0);

  chassis.pid_drive_set(-20, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(70, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(90, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(135, TURN_SPEED); //line up with red ball near lower goal entrance
  chassis.pid_wait();

  chassis.pid_drive_set(20, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);

  pros::delay(1500);

  intake.move(0);
  ramp.move(0);

  chassis.pid_drive_set(20, DRIVE_SPEED, true); //reach lower center goal
  chassis.pid_wait();

  intake.move(-127);
  ramp.move(-127); //score all 7 red balls into lower center goal

  pros::delay(7000);

  intake.move(0);
  ramp.move(0);

  chassis.pid_drive_set(-15, DRIVE_SPEED, false);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-135, TURN_SPEED); //45 degrees + 90 degrees
  chassis.pid_wait();

  chassis.pid_drive_set(40, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(25, DRIVE_SPEED, true); //enter the red parking zone to park robot
  chassis.pid_wait();
  //end of autonomous, no use of flipper because I don't know what that does :), though might be useful for more efficiency to go for higher center goal than lower one.
  //Auto ends with a long goal control zone filled, lower center goal control zone, cleared blue and red parking zone, emptied tube, and robot parked in red zone.
  
}

void autonomousWinPoint(){

  chassis.drive_imu_reset();

  chassis.pid_drive_set(20, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(17, DRIVE_SPEED, false);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);

  chassis.pid_drive_set(30, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);
  /*
  chassis.drive_imu_reset();
  chassis.pid_turn_set(25, TURN_SPEED);
  chassis.drive_imu_reset();
  chassis.pid_turn_set(-50, TURN_SPEED);
  chassis.drive_imu_reset();
  chassis.pid_turn_set(50, TURN_SPEED);
  chassis.drive_imu_reset();
  chassis.pid_turn_set(-50, TURN_SPEED);
  chassis.drive_imu_reset();
  chassis.pid_turn_set(50, TURN_SPEED);
  chassis.drive_imu_reset();
  chassis.pid_turn_set(-50, TURN_SPEED);
  chassis.drive_imu_reset();
  chassis.pid_turn_set(50, TURN_SPEED);
  chassis.drive_imu_reset();
  chassis.pid_turn_set(-50, TURN_SPEED);
*/
  pros::delay(3000);

  intake.move(0);
  ramp.move(0);
  tongue.set(false);

  chassis.pid_drive_set(-29, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);
  flipper.move(127);

  pros::delay(4000);

  intake.move(0);
  ramp.move(0);
  flipper.move(0);

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(135, TURN_SPEED);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);

  chassis.pid_drive_set(45, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(-127);
  ramp.move(-127);

  pros::delay(1500);

  intake.move(0);
  ramp.move(0);
  //finish

}


void autonomousWinPoint2(){

  chassis.drive_imu_reset();

  chassis.pid_drive_set(20, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(17, DRIVE_SPEED, false);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);

  chassis.pid_drive_set(30, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);

  pros::delay(3000);

  intake.move(0);
  ramp.move(0);

  tongue.set(false);

  chassis.pid_drive_set(-29, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);
  flipper.move(127);

  pros::delay(4000);

  intake.move(0);
  ramp.move(0);
  flipper.move(0);

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(-135, TURN_SPEED);
  chassis.pid_wait();
  
  intake.move(127);
  ramp.move(127);

  chassis.pid_drive_set(25, DRIVE_SPEED, true);
  chassis.pid_wait();

  pros::delay(1000);

  intake.move(0);
  ramp.move(0);

  chassis.drive_imu_reset();

  chassis.pid_turn_set(180, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-20, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127); //make balls leave from the back into the higher center goal
  ramp.move(127);

  pros::delay(1500);

  intake.move(0);
  ramp.move(0);
  //finish
}

void autonomousWinPoint3(){

  chassis.drive_imu_reset();

  chassis.pid_drive_set(37, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);

  chassis.pid_drive_set(30, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);

  pros::delay(3000);

  intake.move(0);
  ramp.move(0);
  tongue.set(false);

  chassis.pid_drive_set(-25, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);
  flipper.move(127);

  pros::delay(4000);

  intake.move(0);
  ramp.move(0);
  flipper.move(0);

  chassis.pid_drive_set(15, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.drive_imu_reset();

  chassis.pid_turn_set(135, TURN_SPEED);
  chassis.pid_wait();

  intake.move(127);
  ramp.move(127);

  chassis.pid_drive_set(45, DRIVE_SPEED, true);
  chassis.pid_wait();

  intake.move(-127);
  ramp.move(-127);

  pros::delay(1500);

  intake.move(0);
  ramp.move(0);
}
void KalahariSkills(){
  chassis.drive_imu_reset();

  chassis.pid_drive_set(28, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();

  tongue.set(true);
  intake.move(127);

  chassis.pid_drive_set(18, DRIVE_SPEED, true);
  chassis.pid_wait();

  //take out all balls from right tube
  ramp.move(127);
  pros::delay(3000);
  chassis.pid_drive_set(-1, DRIVE_SPEED, true);
  chassis.pid_wait();
  chassis.pid_drive_set(1, DRIVE_SPEED, true);
  pros::delay(2000);
  ramp.move(0);
  chassis.pid_wait();

  chassis.pid_drive_set(-14, DRIVE_SPEED, true);
  chassis.pid_wait(); // move back

  chassis.pid_turn_set(236, TURN_SPEED);
  chassis.pid_wait(); // turn towards middle 

  tongue.set(false);
  chassis.pid_wait();  
    
  chassis.pid_drive_set(42.5, DRIVE_SPEED, true);
  chassis.pid_wait(); //move foward

  chassis.pid_turn_set(295, TURN_SPEED); //originally 292
  chassis.pid_wait(); // turn towards opp side 
  
  chassis.pid_drive_set(52.5, DRIVE_SPEED, true); // originally 55.5
  chassis.pid_wait(); //move foward

  chassis.pid_turn_set(270, TURN_SPEED);
  chassis.pid_wait(); // turn towards goal 

  chassis.pid_drive_set(-20, DRIVE_SPEED, true);
  chassis.pid_wait(); //move foward

  //chassis.drive_imu_reset();//imu reset

  //score the points into the long goal
  ramp.move(127);
  flipper.move(127);
  pros::delay(5000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);

  tongue.set(true);
  chassis.pid_turn_set(270, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(30, DRIVE_SPEED, true);
  chassis.pid_wait();

  //take out all of the balls from the 2nd tube
  intake.move(127);
  ramp.move(127);
  pros::delay(3000);
  chassis.pid_drive_set(-1, DRIVE_SPEED, true);
  chassis.pid_wait();
  chassis.pid_drive_set(1, DRIVE_SPEED, true);
  pros::delay(1500);
  ramp.move(0);
  chassis.pid_wait();

  chassis.pid_drive_set(-32, DRIVE_SPEED, true);
  chassis.pid_wait();

  ramp.move(127);
  flipper.move(127);
  pros::delay(5000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);
  tongue.set(false);
  chassis.pid_wait();

  chassis.pid_drive_set(14, DRIVE_SPEED, true);
  chassis.pid_wait(); // move foward

  chassis.pid_turn_set(180, TURN_SPEED);
  chassis.pid_wait(); //turn towads left side 

  chassis.pid_drive_set(88, DRIVE_SPEED, true); 
  chassis.pid_wait(); // move foward 

   chassis.pid_turn_set(270, TURN_SPEED);
  chassis.pid_wait(); //turn towads 3rd tube

  //opposite side
  tongue.set(true);
  intake.move(127);
  chassis.pid_drive_set(16, DRIVE_SPEED, true);
  chassis.pid_wait(); // move foward
  ramp.move(127);
  pros::delay(3000);
  chassis.pid_drive_set(-1, DRIVE_SPEED, true);
  chassis.pid_wait();
  chassis.pid_drive_set(1, DRIVE_SPEED, true);
  pros::delay(1500);
  ramp.move(0);
  chassis.pid_wait(); //All balls removed from the 3rd tube

  chassis.pid_drive_set(-14, DRIVE_SPEED, true);
  chassis.pid_wait(); // move back

  chassis.pid_turn_set(56, TURN_SPEED);
  chassis.pid_wait(); // turn towards middle 2nd time

  tongue.set(false);
  chassis.pid_wait();  
    
  chassis.pid_drive_set(43.5, DRIVE_SPEED, true);
  chassis.pid_wait(); //move foward

  chassis.pid_turn_set(115, TURN_SPEED); //originally 292
  chassis.pid_wait(); // turn towards opp side 
  
  chassis.pid_drive_set(54.5, DRIVE_SPEED, true); // originally 55.5
  chassis.pid_wait(); //move foward

  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait(); // turn towards goal 

  chassis.pid_drive_set(-20, DRIVE_SPEED, true);
  chassis.pid_wait(); //move foward

  //chassis.drive_imu_reset();//imu reset

  //score the points into the long goal
  ramp.move(127);
  flipper.move(127);
  pros::delay(5000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);

  tongue.set(true);
  chassis.pid_turn_set(90, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(30, DRIVE_SPEED, true);
  chassis.pid_wait();

  /*
  //take out all of the balls from the tube across from original tube
  intake.move(127);
  ramp.move(127);
  pros::delay(3000);
  chassis.pid_drive_set(-1, DRIVE_SPEED, true);
  chassis.pid_wait();
  chassis.pid_drive_set(1, DRIVE_SPEED, true);
  pros::delay(1500);
  ramp.move(0);
  chassis.pid_wait();

  chassis.pid_drive_set(-28, DRIVE_SPEED, true);
  chassis.pid_wait();

  ramp.move(127);
  flipper.move(127);
  pros::delay(5000);
  intake.move(0);
  ramp.move(0);
  flipper.move(0);
  tongue.set(false);
  chassis.pid_wait();

  */
  chassis.pid_drive_set(12, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(5, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(38, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(0, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(38, 137, true);
  chassis.pid_wait();//Park and push balls out

  chassis.pid_drive_set(-3,DRIVE_SPEED, true);
  chassis.pid_wait();//Move into the center of the park
  






  

  //Move to other side here:
  // chassis.pid_drive_set(-14, DRIVE_SPEED, true);
  // //First score here:
  // tongue.set(true);
  // intake.move(127);

  // chassis.pid_drive_set(15, DRIVE_SPEED, true);
  // chassis.pid_wait();

  // //take out all balls from right tube
  // ramp.move(127);
  // pros::delay(3000);
  // chassis.pid_drive_set(-1, DRIVE_SPEED, true);
  // chassis.pid_wait();
  // chassis.pid_drive_set(1, DRIVE_SPEED, true);
  // pros::delay(3000);
  // ramp.move(0);

  // chassis.pid_drive_set(-28, DRIVE_SPEED, true);
  // chassis.pid_wait();   //score all 3 balls into right long goal
  // ramp.move(127);
  // flipper.move(127);
  // pros::delay(9000);
  // intake.move(0);
  // ramp.move(0);
  // flipper.move(0);

}
void kalahariSkills2(){

  chassis.pid_drive_set(6, DRIVE_SPEED, true);
  chassis.pid_wait();

}