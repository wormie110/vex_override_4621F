#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <cmath>

// left motor group
pros::MotorGroup left_motor_group({-6, -7}, pros::MotorGears::blue);
// right motor group
pros::MotorGroup right_motor_group({15, 4}, pros::MotorGears::blue);
// lift motors
pros::MotorGroup lift_motors({-13, 12}, pros::MotorGears::green);
pros::Motor intake(5);
pros::adi::DigitalOut intakelift('A');
pros::Optical color_sensor(8);
pros::Motor toggle (3);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group, // left motor group
                              &right_motor_group, // right motor group
                              16, // 16 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
                              360, // drivetrain rpm is 360
                              2 // horizontal drift is 2 (for now)
);

// imu
pros::Imu imu(9);
/*horizontal tracking wheel encoder

pros::Rotation horizontal_encoder(20);
// horizontal tracking wheel
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, -5.75);*/
;
// adds the controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);
// odometry settings
lemlib::OdomSensors sensors(nullptr, // vertical tracking wheel 1, set to null
                            nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            nullptr, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0.1, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(2.1, // proportional gain (kP)
                                              0.1, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);


void initlift(){
lift_motors.move(25);
pros::delay(300);
if (lift_motors.get_current_draw() == 5000) {
lift_motors.move(0);
pros::delay(500);
lift_motors.tare_position();
}
}

void motor_temp_safety(){
// prints temp of the motors in celcius, then vibrates when close to overheating
controller.clear();
pros::delay(50);
while (true) {
double motor_temp = ((left_motor_group.get_temperature() + right_motor_group.get_temperature())/2);
double lift_temp = (lift_motors.get_temperature());
double intake_temp = (intake.get_temperature());
 controller.print(0, 0, "DT Temp: %.0f", motor_temp);
 pros::delay(60);
 controller.print(1, 0, "Lift Temp: %.0f", lift_temp);
 pros::delay(60);
 controller.print(2, 0, "Intake Temp: %.0f", intake_temp);
 pros::delay(500);
 if (left_motor_group.get_temperature() >= 50 or right_motor_group.get_temperature() >= 50) {
 controller.rumble("- - -");
 controller.print(0, 0, "DT Temp: %.0f", motor_temp);
 pros::delay(60);
 controller.print(1, 0, "Lift Temp: %.0f", lift_temp);
 pros::delay(60);
 controller.print(2, 0, "Intake Temp: %.0f", intake_temp);
 pros::delay(60);
 controller.print(2, 0, "DT OVERTEMP");
 pros::delay(500);
 }
 if (lift_temp >= 50) {
 controller.rumble(". . .");
 controller.print(0, 0, "DT Temp: %.0f", motor_temp);
 pros::delay(60);
 controller.print(1, 0, "Lift Temp: %.0f", lift_temp);
 pros::delay(60);
 controller.print(2, 0, "Intake Temp: %.0f", intake_temp);
 pros::delay(60);
 controller.print(2, 0, "LIFT OVERTEMP");
 pros::delay(500);
 }
}
}
// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors // odometry sensors
);

// initialize function. Runs on program startup
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    color_sensor.set_led_pwm(100);
    while (imu.is_calibrating()) {
        pros::delay(20);
    }
    // print position to brain screen
    pros::Task temp_Task(motor_temp_safety);
    //pros::Task init_lift_Task(initlift);
    pros::Task screen_task([=]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            pros::lcd::print(3, "lift mnotors: %.0f", lift_motors.get_position());
            pros::lcd::print(5, "hue %.0f" , color_sensor.get_hue());
            //seperate stuff for the lift motors power draw (helps us see load)
        auto powers = lift_motors.get_power_all();
        pros::lcd::print(4, "lift load: %.1f W", (powers[0] + powers[1]) / 2.0);
            // delay to save resources
            pros::delay(100);
        }
    });
}

bool auto_toggle = false;
bool lift_auto = false;
void opcontrol() {
    //brake set for lift
    lift_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    
    
    // loop forever
    while (true) {
        const double color = color_sensor.get_hue();
        // get left y and right x positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        double pos = lift_motors.get_position();
        // move the robot
        chassis.arcade(leftY, rightX);
        //auto toggle
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
        auto_toggle = true;
    }
        /*if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
        auto_toggle = true;
    }*/
    if (auto_toggle) {
        if ((color > 215 && color < 225) == false) {
            //PUT A NEGATIVE ON THE NUMBER IF IT SPINS THE WRONG WAY
            toggle.move(127);
        } else {
            toggle.move(0);
            auto_toggle = false;
        }
    }
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)){
        toggle.move(75);
    }
    else {
    toggle.move(0);
    }
    /*if (auto_toggle) {
        if ((color > 215 && color < 225) == false) {
            //PUT A NEGATIVE ON THE NUMBER IF IT SPINS THE WRONG WAY
            toggle.move(127);
        } else {
            toggle.move(0);
            auto_toggle = false;
        }
    }*/

        //moves lift down
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) and pos < 0){
        lift_auto = false;
        lift_motors.move(50);
        }
        //moves lift up
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) and pos > -3500){
            lift_auto = false;
        lift_motors.move(-127);
        }
        else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)){
            lift_auto =  true;
            lift_motors.move_absolute(0, 127);
        }
        else if (!lift_auto) {
            lift_motors.move(0);
        }
        
        //moves intake up
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
        intake.move(127);

        }
        //moves intaske down
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
        intake.move(-127);

        }
        else {
            intake.move(0);
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)){
            lift_motors.tare_position_all();
            controller.rumble("-");
        }
        // delay to save resources
        pros::delay(20);
    }
}

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
    static bool pressed = false;
    pressed = !pressed;
    if (pressed) {
        pros::lcd::set_text(2, "center button");
    } else {
        pros::lcd::clear_line(2);
    }
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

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
void autonomous() {
chassis.setPose(-62, 0, 270);
lift_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
pros::Task liftlift ([]{
lift_motors.move_relative(-1200, 127); 
});
toggle.move_relative(900, 127);
chassis.moveToPoint(-58.97, 0, 500 {.forwards = false, .minSpeed = 100, .earlyExitRange = 3});
chassis.moveToPoint(-47.5, -20, 1500, {.forwards = false, .maxSpeed = 80});
chassis.waitUntilDone();

pros::delay(100);
lift_motors.move_relative(1000, 127);
for (int i = 0; i<8; i++) {
    pros::lcd::print(6, "pos %.0f vel %.0f", lift_motors.get_position(), lift_motors.get_actual_velocity());
    pros::lcd::print(7, "cur %d tmp %.0f", (int)lift_motors.get_current_draw(), lift_motors.get_temperature());
    pros::delay(100);
}

intake.move(127);
pros::delay(500);
chassis.moveToPoint(-47.5, -5, 1500,{.minSpeed = 60, .earlyExitRange = 2});
/*chassis.turnToHeading(320, 500, {.earlyExitRange = 2});
chassis.waitUntilDone();
lift_motors.move_relative(300, 127);
intake.move(-127);
chassis.moveToPoint(-35, -10, 2000, {.forwards = false, .minSpeed = 45, .earlyExitRange = 4});
chassis.turnToPoint(-23, -24, 500, {.forwards = false, .earlyExitRange = 2});
chassis.moveToPoint(-23, -24, 4000, {.forwards = false, .maxSpeed = 40, .earlyExitRange = 2});
chassis.turnToPoint(-48, -24, 500, {.forwards = false});
pros::delay(50);
lift_motors.move_absolute(1400, 127);
chassis.moveToPoint(-37.49, -23.66, 5000, {.forwards = false, .maxSpeed = 75});*/
}


/*pros::delay(1000);
chassis.moveToPoint(-27.97, -28.16, 5000);
chassis.turnToHeading(45, 5000);
chassis.moveToPoint(-47.36, -46.69, 5000, {.maxSpeed = 100, .forwards = false});
chassis.turnToHeading(180, 5000);
chassis.moveToPoint(-47.19, -33.01, 5000, {.maxSpeed = 103, .forwards = false});
*/