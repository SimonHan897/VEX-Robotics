#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/optical.hpp"
#include "pros/rtos.hpp"
#include <sys/signal.h>

// controller
pros::Controller controller_main(pros::E_CONTROLLER_MASTER);
pros::Controller controller_secondary(pros::E_CONTROLLER_PARTNER);

// Colour Sensor
pros::Optical Color(6);

// Rotation Sensors
pros::Rotation LadyB_rot(-11);

// Motors
pros::MotorGroup LadyB({-5,2}, pros::MotorGears::green);
pros::Motor Intake(-3, pros::MotorGears::blue);

// Pneumatics
pros::adi::DigitalOut Tipper('G');
pros::adi::DigitalOut Tail('H');
pros::adi::DigitalOut Doinker_R('E');
pros::adi::DigitalOut Doinker_L('F');
pros::adi::DigitalOut Pto('D');
pros::adi::DigitalOut Tower('C');

// motor groups
pros::MotorGroup left_side_motors({16, -15, -14}, pros::MotorGears::blue);
pros::MotorGroup right_side_motors({-19, 18, 17}, pros::MotorGears::blue);

// Inertial Sensor on port 10
pros::Imu imu(21);

// tracking wheels
// create a v5 vertical rotation sensor on port 1 (+)forward
pros::Rotation vertical_sensor(13);
// create a v5 horizontal rotation sensor on port 1 (+)right
pros::Rotation horizontal_sensor(12);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontal_sensor, lemlib::Omniwheel::NEW_2, -3); //0.5
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&vertical_sensor, lemlib::Omniwheel::NEW_2, -0.393);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_side_motors, // left motor group
                              &right_side_motors, // right motor group
                              11.25, // 11.25 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
                              450, // drivetrain rpm is 450
                              8 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(7,
                                            0,
                                            12,
                                            3,
                                            1,
                                            100,
                                            3,
                                            500,
                                            10
);


// angular motion controller
lemlib::ControllerSettings angularController(2.03, // proportional gain (kP)
                                            0.1, // integral gain (kI)
                                            14, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in degrees
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in degrees
                                            500, // large error range timeout, in milliseconds
                                            0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);


void initialize() {

    pros::lcd::initialize();
    chassis.calibrate();
    LadyB.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    Color.set_integration_time(5);
    Color.set_led_pwm(100);
    LadyB_rot.set_position(1 * 100);
    Intake.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    pros::lcd::initialize(); // initialize brain screen

    // Motors Initialize
	left_side_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_side_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    LadyB.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    Intake.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        while (true) {
            // Clear the relevant lines only (reduces flickering)
            for (int i = 0; i <= 5; i++) {
                pros::screen::print(pros::E_TEXT_MEDIUM, i, "%-20s", " "); // Clear line with spaces
            }
    
            // Position Data (Lines 0-1)
            pros::screen::print(pros::E_TEXT_MEDIUM, 0, "X: %-6.1f  Y: %-6.1f", 
                              chassis.getPose().x, 
                              chassis.getPose().y);
            pros::screen::print(pros::E_TEXT_MEDIUM, 1, "Heading: %-6.1f°", 
                              chassis.getPose().theta);
    
            // Temperature Data (Lines 3-4)
            pros::screen::print(pros::E_TEXT_MEDIUM, 3, "Drive: %2.0f°C | %2.0f°C",
                              left_side_motors.get_temperature(),
                              right_side_motors.get_temperature());
            pros::screen::print(pros::E_TEXT_MEDIUM, 4, "Mech: %2.0f°C | %2.0f°C",
                              LadyB.get_temperature(),
                              Intake.get_temperature());
    
            pros::delay(150); // Optimal refresh rate (about 6-7 FPS)
        }
    });

}


// const double kP = 2;
double armTarget = 0;
bool toggleArmPosition = false;
bool wall_stake = false;
bool alliance_stake = false;
bool goal_score = false;

const double kP = 1.7;  // Reduced P for smoother moves
const double kI = 0.001; // Tiny I to avoid windup
const double kD = 3;  // Strong D to kill oscillations

const double maxPower = 127.0;
const double minPower = 10.0; 
const double deadband = 0.5;  
const double integralLimit = 15; // Lower limit for less windup

double lastError = 0;
double integral = 0;

void updateArm() {
    LadyB.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); // Stop arm from "drifting"

    while (true) {
        double currentAngle = LadyB_rot.get_position() / 100.0;
        double error = armTarget - currentAngle;

        // Reset integral if close enough to target
        if (fabs(error) < deadband) {
            integral = 0;
        } else {
            integral += error;
            integral = std::clamp(integral, -integralLimit, integralLimit);
        }

        // Derivative (with smoothing for less sudden changes)
        double derivative = (error - lastError) * 0.9;
        // double dt = 0.01; // 20 ms loop time (convert to seconds)
        // double derivative = (error - lastError) / dt; // Proper derivative calculation


        // PID calculation
        double power = (kP * error) + (kI * integral) + (kD * derivative);

        // Clamp power
        power = std::clamp(power, -maxPower, maxPower);

        // Soft stop — slower as it gets close to the target
        if (fabs(error) < deadband) {
            LadyB.move(0); 
        } else if (fabs(error) < 10) {  // Gradually slow down near target
            LadyB.move(power * 0.5);  
        } else {
            LadyB.move(power);
        }
        
        
        lastError = error;
        pros::delay(10);
    }
}

//------------------------COLOUR SORT----------------------//
// Color Sorting Task Variables (place with your other global variables)
// bool keepSorting = true;
bool intakeRunning = false;
bool intakeReversing = false;
bool sorting = false;
bool autonRunning = false;

// enum Color readColor() {
//     int hue = Color.get_hue();
//     if (hue > 0 && hue < 20) {
//         return RED;
//     } else if (hue > 170 && hue < 250) {
//         return BLUE; 
//     }
//     return UNKNOWN;
// }

// This function spins intake until the specified color is detected, then stops it
void isColorDetected(int targetHueMin, int targetHueMax) {
    sorting = true; // Flag to avoid interference with color_sorting_task
    intakeRunning = false; // Stop any ongoing intake task
    Intake.move_velocity(600); // Start intake

    while (true) {
        int hue = Color.get_hue();
        if (hue > targetHueMin && hue < targetHueMax) {
            break; // Color detected!
        }
        pros::delay(10); // Prevent CPU overload
    }

    Intake.move_velocity(0); // Stop intake once color is found
    sorting = false; // Allow normal color sorting again
}


// Color Sorting Task Function (place with your other functions)
void color_sorting_task() {

    while (1) {
        
        if(!autonRunning){
            // Check controller input
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
                intakeRunning = true;
                intakeReversing = false;
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
                intakeReversing = true;
                intakeRunning = false;
            } else {
                intakeRunning = false;
                intakeReversing = false;
                Intake.move_velocity(0);
                sorting = false;
            }
        }

        if (autonRunning){

        }

        // Color detection logic - only in auto-eject mode
        if (intakeRunning && !sorting) {
            Intake.move_velocity(600); // Run intake forward
            
            // Detect red (adjust hue range as needed for your sensor)
            if (Color.get_hue() > 0 && Color.get_hue() < 20) {
                sorting = true;
                pros::delay(20); // Short delay to confirm detection
                Intake.move_velocity(0); // Stop intake
                pros::delay(60); // Ejection delay
                
                // Resume intake if still commanded
                if (intakeRunning) {
                    Intake.move_velocity(600);
                }
                sorting = false;
            }
        } 
    else if (intakeReversing && !autonRunning) {
            Intake.move_velocity(-600); // Run intake in reverse
        } 
        else if (!intakeRunning && !intakeReversing && !sorting) {
            Intake.move_velocity(0); // Stop intake
            Intake.set_brake_mode(pros::E_MOTOR_BRAKE_COAST); 
        }

        pros::delay(20);
    }
}


/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */


/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {


    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 39, 2000);

    // autonRunning = true;
    // LadyB_rot.set_position(30 * 100);

    // pros::Task* armPID = new pros::Task(updateArm); // Create a new task for updateArm
    // pros::Task* colorTask = new pros::Task(color_sorting_task);

    // chassis.setPose(-1, 0.5, 130);

    // armTarget = 210; // alliance stake
    // pros::delay(400);

    // chassis.moveToPoint(-13, 10, 600, {.forwards = false});
    // chassis.turnToPoint(-13, 30, 350, {.forwards = false});
    // armTarget = 0;
    // chassis.moveToPoint(-13, 25, 480, {.forwards = false});
    // chassis.moveToPoint(-13, 38, 550, {.forwards = false, .maxSpeed = 100});
    // chassis.waitUntilDone();
    // // pros::delay(50);
    // Tail.set_value(true); // first mobile goal
    // pros::delay(50);

    // chassis.turnToPoint(3.5, 48, 600);
    // chassis.moveToPoint(3.5, 48, 800); // first ring
    // chassis.turnToHeading(33, 600);
    // chassis.waitUntilDone();
    // Doinker_L.set_value(true); // first ring
    // pros::delay(200);
    // chassis.moveToPoint(5.5, 52, 500);
    // chassis.turnToHeading(19, 500); // second ring
    // chassis.waitUntilDone();
    // Doinker_R.set_value(true); // first ring
    // pros::delay(200);

    



    // 21, -13, 20
    // heading 25 



    // chassis.turnToPoint(-35, 38, 500);
    // intakeRunning = true;
    // chassis.moveToPoint(-37, 38, 700); // first ring 800
    // chassis.waitUntilDone();

    // chassis.turnToPoint(-44, 8, 450); //-42, 5
    // chassis.moveToPoint(-44, 8, 950); //-42, 5
    // Tipper.set_value(true);
    // chassis.turnToPoint(-55, -3, 400);//-53, -3, 400
    // chassis.moveToPoint(-56, -5, 900); // corner ring -54, -4, 800
    // chassis.moveToPoint(-34, 13, 700, {.forwards = false}); //750
    // // pros::delay(300);
    
    // chassis.turnToPoint(15, 13, 650); //700
    // chassis.waitUntilDone();
    // Tipper.set_value(false);
    // chassis.moveToPoint(11, 13, 2200); // middle ring stack eject //1950
    // chassis.moveToPoint(40, 13, 900, {.maxSpeed = 85}); // score opponent and top ring
    // chassis.waitUntilDone();
    // pros::delay(550);
    // intakeRunning = false;
    // Intake.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); 
    // pros::delay(200); // 150
    // Tail.set_value(false); // release first goal
    // // isColorDetected(0, 20);
    // pros::delay(50);

    // chassis.turnToPoint(37.5, 25, 450, {.forwards = false}); // turn to the second goal //39.5, 20.5
    // chassis.moveToPoint(37.5, 25, 530, {.forwards = false}); 
    // chassis.turnToPoint(37.5, 35, 270, {.forwards = false}); 
    // chassis.moveToPoint(37.5, 38, 550, {.forwards = false, .maxSpeed = 90});
    // chassis.waitUntilDone();
    // // pros::delay(50); //50
    // Tail.set_value(true); // second mobile goal
    // pros::delay(50);

    // chassis.turnToPoint(63, 38, 500); // turn to last ring 38
    // intakeRunning = true;
    // Intake.set_brake_mode(pros::E_MOTOR_BRAKE_COAST); 
    // chassis.moveToPoint(63, 38, 700); // last ring 38
    // pros::delay(100);
    // chassis.waitUntilDone();

    // chassis.moveToPoint(39.5, 38, 550, {.forwards = false});
    // chassis.waitUntilDone();
    // armTarget = 60;
    // chassis.moveToPoint(28, 50, 1500, {.forwards = false});
    // autonRunning = false;
    // chassis.waitUntilDone();
    // intakeRunning = false;
  


}

/**
 * Runs in driver control
 */
 void opcontrol() {

	bool tipperState = false;
	bool tailState = false;
    bool doinkerLState = false;
    bool doinkerRState = false;
    bool ptoState = false;
    bool towerState = false;
    int arm_angle = 60;
    bool intakeRunning = false;
    bool autonRunning = false;
 
    
    pros::Task armControl(updateArm);
    pros::Task colorTask(color_sorting_task);

    // loop forever
    while (true) {
        bool autonRunning = false;
        
        // drive code
        // get left y and right x positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        // move the robot
        chassis.arcade(leftY, rightX);

        // Arm Control
        arm_angle = LadyB_rot.get_position() / 100.0;

        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            wall_stake = true;
            armTarget = 205; // 210
        }
        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            goal_score = true;
            armTarget = 230; //230
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            wall_stake = false;
            toggleArmPosition = !toggleArmPosition;
            armTarget = toggleArmPosition ? 33 : 70; //33 : 70
        } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            wall_stake = !wall_stake;
            toggleArmPosition = false;
            armTarget = wall_stake ? 163 : 1; //163 : 1
            Intake.move(toggleArmPosition ? -10 : 0);
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            chassis.setPose(0,0,0);
            armTarget = 180;
            chassis.moveToPose(0, -6, 0, 600);
            armTarget = 205;
        }

		// // Intake control
        // if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
        //     Intake.move_velocity(600);
        // } 
        // else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
        //     Intake.move_velocity(-600);
        // } 
        // else {
        //     Intake.move_velocity(0);
        //     Intake.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        // }

        // Tipper toggle
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            tipperState = !tipperState;
            Tipper.set_value(tipperState);
        }

		// Tail toggle
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
            tailState = !tailState;
            Tail.set_value(tailState);
        }
    
        // // Doinker left toggle
        // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
        //     doinkerLState = !doinkerLState;
        //     Doinker_L.set_value(doinkerLState);
        // }

        // // Doinker right toggle
        // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
        //     doinkerRState = !doinkerRState;
        //     Doinker_R.set_value(doinkerRState);
        // }

        // Pto Toggle
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            ptoState = !ptoState;
            Pto.set_value(ptoState);
        }

        // Tower Toggle
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            towerState = !towerState;
            Tower.set_value(towerState);
        }


        // delay to save resources
        pros::delay(25);
    }
}