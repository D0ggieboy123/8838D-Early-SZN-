#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 127;
const int TURN_SPEED = 115;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(16.0, 0.0, 80.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(7.4, 0.0, 45.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(8.5, 0.0, 55.0, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.6, 0.0, 75.25);           // Swing constants
  chassis.pid_odom_angular_constants_set(7.0, 0.0, 65.5);    // Angular control for odom motions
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


/**
// Resets the lift
void reset_lift(int target_height){
  liftPID.target_set(target_height);
  pros::delay(1000);
  two_lift.move_absolute(-two_bar, 80);
  liftPID.target_set(0);
}
*/

//Calculates the desired position the lift wants to go to
void lift_auto(double target) {
  lift_pid.target_set(target);
  while (lift_pid.exit_condition({l_lift, r_lift}, true) == ez::RUNNING) {
    double output = lift_pid.compute(l_lift.get_position());
    set_lift(output);
    pros::delay(ez::util::DELAY_TIME);
  }
  set_lift(0);
}


void toggle_target(double target) {
  toggle_move.target_set(target);
  while (toggle_move.exit_condition({l_toggle, r_toggle}, true) == ez::RUNNING) {
    double output = toggle_move.compute(l_toggle.get_position());
    set_toggle(output);
    pros::delay(ez::util::DELAY_TIME);
  }
  set_toggle(0);
}


void reset_axis(bool is_x_side = true, bool is_y_side = true){

  double x_dist = (d_1.get() / 25.4);  // X Axis Distance in Inches from the sensors to the wall
  double y_dist = (d_2.get() / 25.4);  // Y Axis Distance in Inches from the sensors to the wall
  
  const int x_offset = 5;  // X Distance Offset in Inches from the center of the robot to the distance sensor(tune this)
  const int y_offset = 5;  // Y Distance Offset in Inches from the center of the robot to the distance sensor(tune this)
  const int max_dist = 72; // Max distance from the center of the field to the wall, in Inches

  double x_new_pos = max_dist - (x_dist + x_offset); // Calculates the new position of each distance and offset for each axis
  double y_new_pos = max_dist - (y_dist + y_offset); // Calculates the new position of each distance and offset for each axis

  x_new_pos = is_x_side ? x_new_pos : -x_new_pos; // Checks whether the distance sensor is facing negative or positive
  y_new_pos = is_y_side ? y_new_pos : -y_new_pos; // Checks whether the distance sensor is facing negative or positive

  chassis.odom_x_set(x_new_pos); // Initiates wall reset with new position from each axis
  chassis.odom_y_set(y_new_pos); // Initiates wall reset with new position from each axis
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
/**
void pid_lift_example(){
  lift_auto(1000);
  lift_wait();

  pros::delay(1000);

  lift_auto(500);
  lift_wait();

  pros::delay(1000);

  lift_auto(0);
  lift_wait();
*/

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

// . . .
// Make your own autonomous functions here!
// . . .

/** 
void skills(){

  claw.set(true);

  chassis.pid_drive_set(8_in, 50, false);
  chassis.pid_wait_quick_chain();

  lift_auto(500);
  lift_wait();

  chassis.pid_drive_set(-2.5_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  lift_auto(-200);
  lift_wait();

  chassis.pid_turn_set(-86.5, TURN_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-13.8_in, 40, false);
  chassis.pid_wait();

  claw.set(false);

  lift_auto(800);
  lift_wait();

  //changed from 140
  chassis.pid_turn_set(-210, TURN_SPEED, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-16_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  lift_auto(100);
  lift_wait();

  claw.set(true);

  lift_auto(400);
  lift_wait();

  chassis.pid_drive_set(18_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-183, TURN_SPEED, ez::cw, false);
  chassis.pid_wait_quick_chain();
  
  lift_auto(-500);
  lift_wait();

  chassis.pid_drive_set(-15_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-23, 40, false);
  chassis.pid_wait();

  claw.set(false);

  lift_auto(1000);
  lift_wait();

  chassis.pid_turn_set(-300, TURN_SPEED, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-15_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  lift_auto(600);
  lift_wait();

  claw.set(true);
} 
*/
/** 
void skills(){
  claw.set(true);

  chassis.pid_drive_set(8_in, 50, false);
  chassis.pid_wait_quick_chain();

  lift_auto(500);
  lift_wait();

  chassis.pid_drive_set(-2.5_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  lift_auto(-200);
  lift_wait();
*/

/**
  chassis.pid_turn_set(-81, TURN_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-14_in, 40, false);
  chassis.pid_wait();

  claw.set(false);

  lift_auto(800);
  lift_wait();

  //changed from 140
  chassis.pid_turn_set(-210, TURN_SPEED, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-16_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  lift_auto(100);
  lift_wait();

  claw.set(true);

  lift_auto(400);
  lift_wait();

  chassis.pid_drive_set(15_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-180, TURN_SPEED, ez::cw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-40_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(100, TURN_SPEED, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-20_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-140, TURN_SPEED, ez::cw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(28_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  lift_auto(-500);
  lift_wait();

  chassis.pid_drive_set(-25_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();
  */
//}



void match_close(){
  r_lift.set_brake_mode(MOTOR_BRAKE_HOLD);
  l_lift.set_brake_mode(MOTOR_BRAKE_HOLD);

  claw.set(true);

  toggle_target(1400);
  toggle_wait();

  chassis.pid_drive_set(12_in, 35, false);
  chassis.pid_wait_quick_chain();

  lift_auto(500);
  lift_wait();
  
  chassis.pid_drive_set(-1.75_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  
  chassis.pid_turn_set(115, TURN_SPEED, ez::cw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-23.7_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(202.5, TURN_SPEED, ez::cw, false);
  chassis.pid_wait_quick_chain();

  lift_auto(-200);
  lift_wait();

  chassis.pid_drive_set(-7.3_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-8.75_in, 65, false);
  chassis.pid_wait();

  claw.set(false);
  
  lift_auto(950);
  lift_wait();

  chassis.pid_turn_set(295, 78, ez::cw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-16.75_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  lift_auto(-200);
  lift_wait();

  pros::delay(200);

  claw.set(true);

  pros::delay(200);

  chassis.pid_drive_set(14.6_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(259.75, TURN_SPEED, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-28.2_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-8.45_in, 65, false);
  chassis.pid_wait();

  claw.set(false);

  lift_auto(1000);
  lift_wait();

  chassis.pid_turn_set(27, TURN_SPEED, ez::cw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-16.5_in, 97, false);
  chassis.pid_wait_quick();

  claw.set(true);

  lift_auto(-400);
  lift_wait();

  chassis.pid_drive_set(10_in, DRIVE_SPEED, false);

}


void match_far(){
  r_lift.set_brake_mode(MOTOR_BRAKE_HOLD);
  l_lift.set_brake_mode(MOTOR_BRAKE_HOLD);

  claw.set(true);

  toggle_target(1400);
  toggle_wait();

  chassis.pid_drive_set(12_in, 35, false);
  chassis.pid_wait_quick_chain();

  lift_auto(500);
  lift_wait();
  
  chassis.pid_drive_set(-1.75_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  
  chassis.pid_turn_set(-115, TURN_SPEED, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-23.7_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-202.5, TURN_SPEED, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  lift_auto(-200);
  lift_wait();

  chassis.pid_drive_set(-7.3_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-8.75_in, 65, false);
  chassis.pid_wait();

  claw.set(false);
  
  lift_auto(950);
  lift_wait();

  chassis.pid_turn_set(-295, 78, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-16.75_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  lift_auto(-200);
  lift_wait();

  pros::delay(200);

  claw.set(true);

  pros::delay(200);

  chassis.pid_drive_set(14.6_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-259.75, TURN_SPEED, ez::cw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-28.2_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-8.45_in, 65, false);
  chassis.pid_wait();

  claw.set(false);

  lift_auto(1000);
  lift_wait();

  chassis.pid_turn_set(-27, TURN_SPEED, ez::ccw, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-16.5_in, 97, false);
  chassis.pid_wait_quick();

  claw.set(true);

  lift_auto(-400);
  lift_wait();

  chassis.pid_drive_set(10_in, DRIVE_SPEED, false);

}
