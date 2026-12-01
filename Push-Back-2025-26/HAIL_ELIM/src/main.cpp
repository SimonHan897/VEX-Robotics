#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/optical.hpp"
#include "pros/rtos.hpp"
#include <sys/signal.h>
#include <atomic>
#include <chrono>

std::atomic<bool> intakeForward(false);    // L1: intake and indexer forward
std::atomic<bool> intakeBackward(false);   // L2: intake and indexer backward
std::atomic<bool> middleGoal(false);       // R1 & R2: middle goal scoring
std::atomic<bool> topGoal(false);          // R2 only: top goal scoring
std::atomic<bool> hookActive(false);       // Hook pneumatic state
std::atomic<bool> red(false); 
std::atomic<bool> trash(false);

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// Intake
pros::MotorGroup Intake({-8,13}, pros::MotorGears::blue);
pros::Motor indexer({-7}, pros::MotorGears::blue);

// Pneumatics
pros::ADIDigitalOut hook('D'); // Hook pneumatic on ADI port A (change port as needed) 
pros::ADIDigitalOut matchLoader('A'); 
pros::ADIDigitalOut park('B'); 
pros::ADIDigitalOut midFlap('E');
pros::ADIDigitalOut hood('C');
pros::Optical color_sensor(8); // initialize color sensor
pros::ADIDigitalOut parkFR('F'); 


// motor groups
pros::MotorGroup left_side_motors({-3, 11, -5, -16}, pros::MotorGears::blue);
pros::MotorGroup right_side_motors({4, 18, -19, 20}, pros::MotorGears::blue);

// Inertial Sensor on port 10
pros::Imu imu(10);

// tracking wheels
// create a v5 vertical rotation sensor on port 1 (+)forward
pros::Rotation vertical_sensor(1);
// create a v5 horizontal rotation sensor on port 1 (+)right
pros::Rotation horizontal_sensor(2);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontal_sensor, lemlib::Omniwheel::NEW_2, -3); //0.5
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&vertical_sensor, lemlib::Omniwheel::NEW_2, 0);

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
                                            14, //13
                                            3,
                                            1,
                                            100,
                                            3,
                                            500,
                                            20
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
// lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
//                                      10, // minimum output where drivetrain will move out of 127
//                                      1.019 // expo curve gain
// );

// // input curve for steer input during driver control
// lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
//                                   10, // minimum output where drivetrain will move out of 127
//                                   1.019 // expo curve gain
// );

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors); //&throttleCurve, &steerCurve


void initialize() {

    pros::lcd::initialize();
    chassis.calibrate();
    pros::lcd::initialize(); // initialize brain screen

    // Motors Initialize
	left_side_motors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    right_side_motors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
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
                              Intake.get_temperature());
    
            pros::delay(150); // Optimal refresh rate (about 6-7 FPS)
        }
    });

}

void intakeFunction() {
	color_sensor.set_led_pwm(100);				        // turn on color sensor led

	while (true) {
		if (middleGoal) {
			// R1 & R2: Middle goal - intake forward, indexer backward, hook active
			Intake.move_voltage(9000);    // Max voltage forward
			indexer.move_voltage(-8000);  // Max voltage backward
			//hook.set_value(false);
			midFlap.set_value(true);
			park.set_value(false);
		}
		else if (topGoal) {
			park.set_value(true); 
			Intake.move_voltage(12000); 
			indexer.move_voltage(12000);   // Max voltage forward
			midFlap.set_value(false); 
		}
		else if (intakeForward) {
			park.set_value(false); 
            Intake.move_voltage(12000); 
			indexer.move_voltage(12000);   // Max voltage forward
			midFlap.set_value(false);  
		}
		else if (intakeBackward) {
			Intake.move_voltage(-12000);   // Max voltage backward
			indexer.move_voltage(-12000);  // Max voltage backward
			midFlap.set_value(false); 
			park.set_value(false); 
		}
		else {
			// No buttons pressed - stop motors
			Intake.move_voltage(0);
			indexer.move_voltage(0);
			midFlap.set_value(false); 
			park.set_value(false); 
		}
		pros::delay(20);
	}
}

void disabled() {
    hook.set_value(true);
}

void competition_initialize() {}

ASSET(example_txt); // '.' replaced with "_" to make c++ happy

void autonomous() {
    std::chrono::seconds CPSLOCLOCKWATCH(18); 
    auto start = std::chrono::high_resolution_clock::now(); 
    left_side_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_side_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    chassis.setPose(-11.7, -2.7, -2.5);
    Intake.move_voltage(12000);
    indexer.move_voltage(7000);
    hood.set_value(true);
    hook.set_value(true);

    // chassis.moveToPoint(-17, 40, 700);
    chassis.turnToPoint(-20, 51.5, 100);
    chassis.moveToPoint(-21, 52, 800); // Intake first ball 51.5
    chassis.waitUntilDone();
    pros::delay(300);

    chassis.moveToPoint(-18, 29, 500, {.forwards = false}); 

    chassis.turnToHeading(-70, 500); // turn to long goal -65
    Intake.move_voltage(12000);
    indexer.move_voltage(7000);
    chassis.moveToPoint(-41, 39, 800);// 41.5
    chassis.waitUntilDone();
    midFlap.set_value(false);
    pros::delay(200);

    matchLoader.set_value(true); // grab 2
    chassis.turnToHeading(-60, 300); // new
    pros::delay(500);

    chassis.moveToPoint(-18, 30, 900, {.forwards = false}); //29
    chassis.turnToHeading(-140, 700); // turn to mid goal -136

    chassis.moveToPoint(-10, 34.5, 500, {.forwards = false}); //34.5
    chassis.turnToHeading(-140, 250); 
    chassis.moveToPoint(-5, 36, 300, {.forwards = false}); //finish moving to mid goal -6, 34.5

    Intake.move_voltage(0);
    // indexer.move_voltage(-8500);
    pros::delay(200);
    indexer.move_voltage(-8500);
    Intake.move_voltage(12000);
    midFlap.set_value(true); // score 4
    
    // chassis.moveToPoint(-7, 36, 500, {.forwards = false});
    pros::delay(800);
    
    while(true){
        auto time = std::chrono::high_resolution_clock::now(); 
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(time-start); 
        if(elapsed > CPSLOCLOCKWATCH){
            break; 
        }
    }

    chassis.moveToPoint(-18.5, 28, 500);// 40.5

    chassis.turnToHeading(-136, 500); // turn to match load
    chassis.moveToPoint(-43.5, -5.8, 1400); //-43, -5.8
    chassis.turnToHeading(-180, 500); // aim to match load
    chassis.moveToPoint(-43.5, -20, 700); // intake match load -43 16.5 800
    chassis.waitUntilDone();
    pros::delay(600); //350

    chassis.moveToPoint(-45, 12, 950, {.forwards = false}); // move to long goal -44 13
    chassis.waitUntilDone();
    park.set_value(true);
    chassis.moveToPoint(-45, 17, 400, {.forwards = false}); //15
    // pros::delay(200);
    indexer.move_voltage(12000); // out take to score
    pros::delay(1500); //1200

    chassis.moveToPoint(-45, -5, 550);
    chassis.turnToHeading(-136, 500); // turn to hook
    park.set_value(false);
    matchLoader.set_value(false);
    chassis.moveToPoint(-37, 10, 600, {.forwards = false}); // move to hook -40
    hook.set_value(false);
    chassis.turnToHeading(-180, 200); // aim to hook

    chassis.moveToPoint(-37, 38, 1500, {.forwards = false, .maxSpeed = 40}); // hook
    chassis.waitUntilDone();
    Intake.move_voltage(0);
    indexer.move_voltage(0);
    // pros::delay(5000);
    chassis.turnToHeading(-130, 10000);




}

/**
 * Runs in driver control
 */
 void opcontrol() {

	hood.set_value(true);
    hook.set_value(true);

    pros::Task intakeTask(intakeFunction);

    bool prevR1 = false;
	bool prevB = false; 
	bool topFlapB = false;

    while (true) {
		// Get left y and right x positions for driving
		int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		chassis.arcade(leftY, rightX); 
		// Get current button states
		bool L1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
		bool L2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
		bool R1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
		bool R2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
		bool b = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y);
		//bool park 
		if(b){
			prevB = !prevB;
			matchLoader.set_value(prevB);
		}
		
		// R1 & R2 together: Middle goal scoring
		if (L1 && L2) {
			middleGoal = true;
			topGoal = false;
			intakeForward = false;
			intakeBackward = false;
		}
		// R2 only: Top goal scoring
		else if (R2) {
			topGoal = true;
			middleGoal = false;
			intakeForward = false;
			intakeBackward = false;
		}
		// L1: Intake and indexer forward
		else if (L2) {
			intakeForward = true;
			intakeBackward = false;
			topGoal = false;
			middleGoal = false;
		}
		// L2: Intake and indexer backward
		else if (L1) {
			intakeBackward = true;
			intakeForward = false;
			topGoal = false;
			middleGoal = false;
		}
		// R1 only (press): Toggle hook pneumatic manually
		else if (R1 && !prevR1) {
			hookActive = !hookActive;
			hook.set_value(hookActive);
			topGoal = false;
			middleGoal = false;
			intakeForward = false;
			intakeBackward = false;
		}
		// No buttons pressed
		else {
			topGoal = false;
			middleGoal = false;
			intakeForward = false;
			intakeBackward = false;
		}
        prevR1 = R1;
    }
}