#include "main.h"
#include "lemlib/api.hpp"
#include <atomic>
#include <chrono>

std::atomic<bool> intakeForward(false);    // L1: intake and indexer forward
std::atomic<bool> intakeBackward(false);   // L2: intake and indexer backward
std::atomic<bool> middleGoal(false);       // R1 & R2: middle goal scoring
std::atomic<bool> topGoal(false);          // R2 only: top goal scoring
std::atomic<bool> hookActive(false);       // Hook pneumatic state
std::atomic<bool> red(false); 
std::atomic<bool> trash(false); 
std::atomic<bool> scoring(false); 
std::atomic<bool> traveling(false); 
std::atomic<bool> intaking(false); 
pros::Controller controller(pros::E_CONTROLLER_MASTER);


pros::MotorGroup right_Drive({1,2,4,-5},pros::MotorGearset::blue); 
pros::MotorGroup left_Drive({-7,-8,9,-10},pros::MotorGearset::blue); 
pros::IMU inertial(20); 
pros::Motor indexer({3},pros::MotorGearset::blue);
pros::MotorGroup intake({15,-16,-19},pros::MotorGearset::blue); 
pros::Rotation hor(14); 
pros::Rotation ver(11); 
pros::Optical color(18); 
pros::ADIDigitalOut hook('B'); 
pros::ADIDigitalOut matchLoader('D'); 
pros::ADIDigitalOut topFlap('C'); 
pros::ADIDigitalOut midFlap('A'); 
pros::ADIDigitalOut park('E'); 
lemlib::TrackingWheel vertical(&ver,lemlib::Omniwheel::NEW_2, -.125); //DUMMY VALUE
lemlib::TrackingWheel horizantle(&hor, lemlib::Omniwheel::NEW_2, -3.25); //DUMMY VALUE

lemlib::Drivetrain drivetrain(&left_Drive, // left motor group
                              &right_Drive, // right motor group
                              11.25, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 4" omnis
                              450, // drivetrain rpm is 360
                              2 // horizontal drift is 2 (for now)
);
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel 1, set to null
                            nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            nullptr, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &inertial// inertial sensor
);


// lateral PID controller
lemlib::ControllerSettings lateral_controller(16.2, // proportional gain (kP) 12 real 7
                                              0, // integral gain (kI)
                                              115, // derivative gain (kD) 39 real 20
                                              3, // anti windup 3
                                              .75, // small error range, in inches 1 (try .25)
                                              100, // small error range timeout, in milliseconds 100
                                              2, // large error range, in inches 3
                                              500, // large error range timeout, in milliseconds 500 
                                              0 // maximum acceleration (slew)
);
//lemlib::ControllerSettings headingController(2.7, 0, 12, 3, 0,0,0,0,0); 

// angular PID controller 5 46 // 4.32,32.4 3,29?
lemlib::ControllerSettings angular_controller(4, // proportional gain (kP) //4,45 //3,20 4/32, 5,44.      // left off at 5,38,3,.5,,100,2,500,0
                                              0, // integral gain (kI).     //3,23
                                              34, // derivative gain (kD).     left off at 27
                                              3, // anti windup //3 
                                              1, // small error range, in degrees //1
                                              100, // small error range timeout, in milliseconds //100
                                            	2, // large error range, in degrees //3
                                              500, // large error range timeout, in milliseconds //500
                                              0 // maximum acceleration (slew) //0
);

lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors // odometry sensors
);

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
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
	float max = 0; 
	float maxY = 0; 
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
                              left_Drive.get_temperature(),
                              right_Drive.get_temperature());
            pros::screen::print(pros::E_TEXT_MEDIUM, 4, "Mech: %2.0f°C | %2.0f°C",
                              intake.get_temperature());
    
            pros::delay(150); // Optimal refresh rate (about 6-7 FPS)
        }
    });
}


void pidTune(){
    //chassis.turnToHeading(90,100000);
    chassis.moveToPoint(0, 48, 10000000000);
	//chassis.moveToPose(24,48,0,4000); 
}
void intakeFunction() {
	color.set_led_pwm(100);				        // turn on color sensor led

	while (true) {
		if (middleGoal) {
			// R1 & R2: Middle goal - intake forward, indexer backward, hook active
			intake.move_voltage(12000);    // Max voltage forward
			indexer.move_voltage(-7000);  // Max voltage backward WAS 9000 before fix
			//hook.set_value(false);
			midFlap.set_value(true); 
			topFlap.set_value(false);
		}
		else if (topGoal) {
			topFlap.set_value(true); 
			intake.move_voltage(12000); 
			indexer.move_voltage(12000);   // Max voltage forward
			midFlap.set_value(false); 

		}
		else if (intakeForward) {
			// L1: Intake and indexer forward, hook inactive
			topFlap.set_value(false); 
			intake.move_voltage(12000); 
			indexer.move_voltage(12000);   // Max voltage forward
			midFlap.set_value(false);  
		}
		else if (intakeBackward) {
			// L2: Intake and indexer backward, hook inactive
			intake.move_voltage(-7000);   // Max voltage backward
			indexer.move_voltage(-12000);  // Max voltage backward
			//hook.set_value(false);
			midFlap.set_value(false); 
			topFlap.set_value(false); 
		}
		else {
			// No buttons pressed - stop motors
			intake.move_voltage(0);
			indexer.move_voltage(0);
			midFlap.set_value(false); 
			topFlap.set_value(false); 
			//topFlap.set_value(false); 
			// Hook maintains its current state when no commands active
		}
		pros::delay(20);
	}
}


/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
}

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

    left_Drive.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_Drive.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    topFlap.set_value(false);

    chassis.setPose(-10, -3.5, -90); //-11.7, -2.7 //-13.5
    hook.set_value(true);
    matchLoader.set_value(true);

    chassis.moveToPoint(-43.5, -5.8, 900); //-44.5, -5.8
    chassis.turnToHeading(-180, 500); // aim to match load
    chassis.waitUntilDone();
    
    intake.move_voltage(10000);
    indexer.move_voltage(7000);
    // chassis.moveToPoint(-43.5, -16.5, 700); // intake match load 16.5 800
    left_Drive.move_voltage(3000);
    right_Drive.move_voltage(3000);
    // chassis.waitUntilDone();
    pros::delay(3500); //350

    chassis.moveToPoint(-43.5, -5, 400, {.forwards = false});
    chassis.turnToHeading(-240, 500); // turn to alley

    chassis.moveToPoint(-59, 13, 700, {.forwards = false}); // move to alley
    chassis.turnToHeading(-180, 500); 
    matchLoader.set_value(false);
    intake.move_voltage(0);
    indexer.move_voltage(0);

    chassis.moveToPoint(-59, 98, 3000, {.forwards = false, .maxSpeed = 90}); // move THROUGH alley
    // chassis.moveToPoint(-59, 90, 3000, {.forwards = false, .maxSpeed = 90}); // move THROUGH alley
    chassis.turnToHeading(-35, 800);

    chassis.moveToPose(-47, 82, 0, 2000, {.forwards = false}); //-46
    chassis.moveToPoint(-46, 74, 700, {.forwards = false}); 
    chassis.waitUntilDone();
    pros::delay(200);
    topFlap.set_value(true); // score on long goal FIRST
    indexer.move_voltage(12000);
    intake.move_voltage(-8000);
    pros::delay(150);
    intake.move_voltage(10000);
    matchLoader.set_value(true);
    pros::delay(1500);
    // chassis.turnToHeading(0, 200);
    chassis.turnToPoint(-44, 106, 300); //-45
    chassis.waitUntilDone();

    // chassis.moveToPoint(-45, 106, 1500); // match load
    left_Drive.move_voltage(3000);
    right_Drive.move_voltage(3000);
    // chassis.waitUntilDone();
    topFlap.set_value(false);
    pros::delay(3500);

    chassis.moveToPoint(-46, 74, 2500, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntilDone();
    pros::delay(200);
    topFlap.set_value(true); // score on long goal SECOND
    indexer.move_voltage(12000);
    intake.move_voltage(-8000);
    pros::delay(150);
    intake.move_voltage(10000);
    pros::delay(1500);

    chassis.moveToPoint(-45, 85, 1000);
    pros::delay(200);
    topFlap.set_value(false);
    pros::delay(200);

    chassis.moveToPoint(-45, 77, 600, {.forwards = false}); // slam into long goal
    chassis.moveToPoint(-45, 90, 700);

    chassis.turnToHeading(-90, 500);
    chassis.moveToPoint(55, 90, 5000, {.forwards = false, .maxSpeed = 90}); // move to the other side 43.5

    // chassis.turnToHeading(0, 500);
    chassis.turnToPoint(55, 111, 500);
    chassis.waitUntilDone();

    // chassis.moveToPoint(-45, 106, 1500); // match load
    left_Drive.move_voltage(3000); // match load
    right_Drive.move_voltage(3000);
    // chassis.waitUntilDone();
    pros::delay(3500);
    left_Drive.move_voltage(0); 
    right_Drive.move_voltage(0); 
    pros::delay(10); 

    chassis.moveToPoint(55, 100, 800, {.forwards = false, .maxSpeed=60});
    chassis.waitUntilDone(); 
    chassis.turnToHeading(-50, 500); // turn to alley -240

    chassis.moveToPoint(69, 90, 700, {.forwards = false}); // move to alley
    chassis.turnToHeading(0, 500); 
    matchLoader.set_value(false);
    intake.move_voltage(0);
    indexer.move_voltage(0);

    chassis.moveToPoint(71, 0, 5000, {.forwards = false, .maxSpeed = 90}); // move THROUGH alley
    chassis.turnToHeading(125, 800);

    chassis.moveToPose(58, 15, -180, 2000, {.forwards = false}); //55
    chassis.moveToPoint(58, 30, 700, {.forwards = false}); //23
    intake.move_voltage(10000);
    chassis.waitUntilDone();
    pros::delay(200);
    topFlap.set_value(true); // score on long goal FIRST
    indexer.move_voltage(12000);
    intake.move_voltage(-8000);
    pros::delay(150);
    intake.move_voltage(10000);
    matchLoader.set_value(true);
    pros::delay(1500);
    // chassis.turnToHeading(-180, 200);
    chassis.turnToPoint(57, 0, 300);
    chassis.waitUntilDone();

    // chassis.moveToPoint(-45, 106, 1500); // match load
    left_Drive.move_voltage(3000);
    right_Drive.move_voltage(3000);
    topFlap.set_value(false);
    pros::delay(3500);

    chassis.moveToPoint(58, 30, 1000, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntilDone();
    pros::delay(200);
    topFlap.set_value(true); // score on long goal SECOND
    indexer.move_voltage(12000);
    intake.move_voltage(-8000);
    pros::delay(150);
    intake.move_voltage(10000);
    pros::delay(1500);

    chassis.moveToPoint(58, 23, 1000);
    matchLoader.set_value(false);
    pros::delay(200);
    topFlap.set_value(false);
    pros::delay(200);

    chassis.moveToPoint(58, 30, 600, {.forwards = false}); // slam into long goal
    chassis.moveToPoint(58, 10, 700);

    // chassis.turnToHeading(90, 500);
    // chassis.moveToPoint(25, 10, 2000, {.forwards = false, .maxSpeed = 90}); // aim to park zone

    intake.move_voltage(0);
    indexer.move_voltage(0);

    // chassis.turnToPoint(10, -20, 500, {.forwards = false}); // 0, -10
    // chassis.moveToPoint(10, -20, 1000, {.forwards = false}); // 0, 10;
    chassis.turnToPoint(15, -25, 500, {.forwards = false, .maxSpeed = 90}); // 0, -10
    chassis.moveToPoint(15, -25, 1000, {.forwards = false, .maxSpeed = 90}); // 0, 10;
    chassis.waitUntilDone();
    left_Drive.move_voltage(-12000);
    right_Drive.move_voltage(-12000);
    pros::delay(800);
    chassis.waitUntilDone();
    left_Drive.move_voltage(0);
    right_Drive.move_voltage(0);




}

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

	// Start intake function in separate thread
	pros::Task intakeTask(intakeFunction);

	// Track previous R1 state for toggle detection
	bool prevR1 = false;
	bool prevB = false; 
	bool topFlapB = false;
	while (true) {
		// Get left y and right x positions for driving
		int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y) / (127/100);
		int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X) / (127/100);

		// Get current button states
		bool L1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
		bool L2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
		bool R1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
		bool R2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
		bool b = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B);
		
		//bool topFlap 
		if(b){
			prevB = !prevB;
			matchLoader.set_value(prevB);
		}
	
		if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)){ 
			//break; 
			intakeTask.suspend(); 
			color.set_led_pwm(100); 
			intake.move_voltage(120000); 
			indexer.move_voltage(120000); 
			midFlap.set_value(true); 
			topFlap.set_value(true); 
			while(true){
				
				pros::delay(10); 
				if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)){
					break; 
				}
				if(color.get_hue() > 200){
					indexer.move_voltage(-120000); 

				}
				if(color.get_hue() < 45){
					// topFlap.set_value(true); 
					indexer.move_voltage(120000); 

				}
			}
			intakeTask.resume(); 
		}

		// Handle button combinations - priority order matters!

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

		// Update previous R1 state for toggle detection
		prevR1 = R1;

		const float TURN_SENSITIVITY = 0.1;
		const float LEFT_DRIFT = 1;
		const float RIGHT_DRIFT = 1;

		double turnVolts = rightX * 0.12;
		double driveVolts = leftY * 0.12 * (1.0 - (std::abs(turnVolts) / 12.0) * TURN_SENSITIVITY);

		left_Drive.move_voltage((driveVolts + turnVolts) * LEFT_DRIFT*1000); 
		right_Drive.move_voltage((driveVolts - turnVolts) * RIGHT_DRIFT*1000); 
	
		// Delay to save resources
		pros::delay(10); 
	}
	intakeTask.suspend();
	pros::delay(500); 
}