#include "controller.h"
#include "math.h"


using namespace pros;

//This robot turn kinetic is as follows (Kp/Kd) 7=14/2 14 is to make robot oscillate
//turnDegreesPID_lib
// 2 passes 950 ms @ 7/20  **most accurate turn	
// 1 passes 660 ms @ 7/56  **fastest turn

//line kinetic goStraightCmPID_lib
//Head Kp 7
//distance Kp 0.4 Kd 5 at speed of 90
//distance Kp 0.1 Kd 1  ??? less Kd, smoother stop


void turn_roller(double turnDegree){
	set_drive_motor_speed(assignDriveSpeed(-50, -10,
                                           -50, -10));
	c::delay(100);//wait for robot to push against roller
	robot.intakeMotorLib.move_absolute(robot.intakeMotorLib.get_position()+turnDegree, 127);
	robot.intake2MotorLib.move_absolute(robot.intake2MotorLib.get_position()+turnDegree, -127);
	c::delay(4 * turnDegree );//delay 300ms to turn 100 degree
	set_drive_motor_speed_zero();
}
void shoot(int count){

		delay(100);
		indexerState = true;

		flyWheelSpeed = flyWheelSpeed - 5;

		delay(300);
		indexerState = false;
		delay(300);

		indexerState = true;
		delay(300);
		indexerState = false;

		if(count==3){
			delay(300);
			indexerState = true;
			delay(300);
			indexerState = false;
		}
		delay(50);
	}


/////////////////////////////////////////////////////////////////////////////////////////
void auton_left_start(int route) {

	robot.inertialSensorLib.tare();


	if(route == LEFT_5 ){
		flyWheelSpeed = 140;
		goStraightCmPID_lib(10, 90, 75, MOVE_BACKWARD, 
								300, 1);		
		displayMessage("first roller");
		turn_roller(200);
		delay(3000);
		goStraightCmPID_lib(10, 96, 60, MOVE_FORWARD, 
							  1200, 1);
		displayMessage("first load");
		shoot(2);
	}else{
		flyWheelSpeed = 127;
		goStraightCmPID_lib(10, 90, 75, MOVE_BACKWARD, 
								300, 1);		
		displayMessage("first roller");
		turn_roller(200);
		goStraightCmPID_lib(10, 90, 80, MOVE_FORWARD, 
							  1000, 1);
	}

    intakeSpeed = -127;

	displayMessage("getting stacked discs");
   	turnDegreesPID_lib(224, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE, 
							 1200, 1);
	
	////////////////////72
	goStraightCmPID_lib(62, 224, 85, MOVE_BACKWARD, 
					 2200, 1);

	goStraightCmPID_lib(50, 220, 40, MOVE_BACKWARD, 
							  1800, 1);

    turnDegreesPID_lib(122, ON_SPOT_TURN, 127, 
	                   CLOCKWISE, 
							 1200, 2);

	displayMessage("2nd load/ 1st load for solo 6");
	shoot(3);
	if(route==LEFT_5){
		return;
	}

	flyWheelSpeed = 140;

	turnDegreesPID_lib(223, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE,
							 1200, 1);

	if(route == LEFT_6){
		displayMessage("getting 3 discs in line");
		goStraightCmPID_lib(140, 223, 90, MOVE_BACKWARD, 
				2500, 1);
								
		turnDegreesPID_lib(155, ON_SPOT_TURN, 127, 
						CLOCKWISE,
								1200, 2);
		displayMessage("3rd load");
		shoot(3);

	}else{
		//SOLO_6
		displayMessage("getting 3 discs in line, go to second roller");
		////////////////////200
		goStraightCmPID_lib(200, 223, 90, MOVE_BACKWARD, 
				4000, 1);

		intakeSpeed = 0;
								
		turnDegreesPID_lib(180, ON_SPOT_TURN, 127, 
						CLOCKWISE,
								1000, 1);

		goStraightCmPID_lib(23, 180, 75, MOVE_BACKWARD, 
								600, 1);

		displayMessage("second roller");
		turn_roller(200);

		goStraightCmPID_lib(12, 167, 60, MOVE_FORWARD, 
							800, 1);

		displayMessage("2nd load");
		shoot(3);
	}

}
////////////////////////////////////////////////////////////////////////////////////////
void auton_right_start(int route) {

  	sys_initial_robot_heading = 270;
	robot.inertialSensorLib.tare();

	flyWheelSpeed =135;
	intakeSpeed = -127 ;

	goStraightCmPID_lib(60, 270, 60, MOVE_BACKWARD, 
							  1500, 1);

	turnDegreesPID_lib(60, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE,
							 1200, 2);

	displayMessage("first load");
	shoot(3);

	intakeSpeed = 0;

	turnDegreesPID_lib(135, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE,
							 1200, 1);

	goStraightCmPID_lib(75, 135, 60, MOVE_BACKWARD, 
							  2000, 1);

	turnDegreesPID_lib(89, ON_SPOT_TURN, 127, 
	                   CLOCKWISE, 
							 1200, 1);

	goStraightCmPID_lib(40, 89, 75, MOVE_BACKWARD, 
							  600, 1);

	displayMessage("turn roller");
	turn_roller(200);


	displayMessage("getting discs in line");
	goStraightCmPID_lib(8, 90, 60, MOVE_FORWARD, 
							  500, 1);

    intakeSpeed = -127;
	
	turnDegreesPID_lib(315, ON_SPOT_TURN, 127, 
	                   CLOCKWISE, 
							 1500, 1);
	//                  175
	goStraightCmPID_lib(165, 315, 90, MOVE_BACKWARD, 
			3000, 1);

	delay(500);

	goStraightCmPID_lib(10, 315, 90, MOVE_FORWARD, 
							  500, 1);

	//                 36				
	turnDegreesPID_lib(40, ON_SPOT_TURN, 127, 
					COUNTER_CLOCKWISE,
							1200, 2);
	displayMessage("2nd load");
	shoot(3);

}
////////////////////////////////////////////////////////////////////////////////////////
void auton_skills() { 
   	sys_initial_robot_heading = 90;
	robot.inertialSensorLib.tare();
	// updatePosition(POSITION_UPDATE_XY, 80.0, 25.0);

	flyWheelSpeed = 124;
	shooter_level = 2;
	
	goStraightCmPID_lib(10, 90, 75, MOVE_BACKWARD, 
							  400, 1);

	displayMessage("1st roller");

	turn_roller(150);

	turnDegreesPID_lib(330, ON_SPOT_TURN, 127, 
	                   CLOCKWISE,
							 1200, 1);
	
	intakeSpeed = -127;
							
	displayMessage("getting single disc");
	
	goStraightCmPID_lib(40, 330, 60, MOVE_BACKWARD, 
							  3000, 1);
	turnDegreesPID_lib(0, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE, 
							 1000, 1);
	intakeSpeed = 0;

	goStraightCmPID_lib(50, 0, 75, MOVE_BACKWARD, 
							  1000, 1);

	displayMessage("2nd roller");

	turn_roller(150);

	goStraightCmPID_lib(10, 0, 60, MOVE_FORWARD, 
							  400, 1);

	turnDegreesPID_lib(83, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE,
							 1000, 2);

	goStraightCmPID_lib(40, 83, 60, MOVE_FORWARD, 
							  2000, 1);
	
	displayMessage("first load");
	shoot(3);

	flyWheelSpeed = 115;

	intakeSpeed = -127;

	displayMessage("getting 3 single discs");
	turnDegreesPID_lib(225, ON_SPOT_TURN, 127, 
	                    COUNTER_CLOCKWISE, 
	 						 1200, 1);
	goStraightCmPID_lib(163, 225, 60, MOVE_BACKWARD, 
							  3500, 1);
	turnDegreesPID_lib(137, ON_SPOT_TURN, 127, 
	                   CLOCKWISE, 
							 1300, 2);

	intakeSpeed = 0;

	displayMessage("second load");
	shoot(3);

	flyWheelSpeed = 115;

    intakeSpeed = -127;

	displayMessage("getting stacked discs");
	turnDegreesPID_lib(220, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE, 
							 1200, 1);
	goStraightCmPID_lib(63, 220, 100, MOVE_BACKWARD, 
							  1400, 1);
	goStraightCmPID_lib(78, 220, 45, MOVE_BACKWARD, 
							  2500, 1);

	turnDegreesPID_lib(272, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE, 
							 1200, 1);

    intakeSpeed = 0;

	goStraightCmPID_lib(35, 272, 75, MOVE_BACKWARD, 
							  800, 1);

	displayMessage("3rd roller");

	turn_roller(150);
	
	goStraightCmPID_lib(87, 270, 60, MOVE_FORWARD, 
							  200, 1);

	turnDegreesPID_lib(220, ON_SPOT_TURN, 127, 
	                   CLOCKWISE,
							 1000, 1);

	goStraightCmPID_lib(88, 220, 60, MOVE_FORWARD, 
							  3000, 1);

	turnDegreesPID_lib(157, ON_SPOT_TURN, 127, 
	                   CLOCKWISE,
							 1200, 2);

	displayMessage("third load");

	shoot(3);

	flyWheelSpeed = 120;

    intakeSpeed = -127;

	displayMessage("getting stacked discs on the line");

	turnDegreesPID_lib(180, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE,
							 1200, 1);	
	goStraightCmPID_lib(60, 180, 100, MOVE_BACKWARD, 
							  1400, 1);

	goStraightCmPID_lib(68, 180, 45, MOVE_BACKWARD, 
							  2200, 1);

    intakeSpeed = 0;

	goStraightCmPID_lib(38, 182, 60, MOVE_BACKWARD, 
							  800, 1);

	displayMessage("4th roller");

	turn_roller(150);
	
	turnDegreesPID_lib(261, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE, 
							 1200, 2);

	intakeSpeed = -127;

	displayMessage("fourth load");
	shoot(3);

	//shooter_level = 2.5;
    robot.armMotorLib.move_absolute(robot.armMotorLib.get_position() + 40, 127);

	flyWheelSpeed = 115;

	displayMessage("getting 3 single discs");
	turnDegreesPID_lib(40, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE, 
							 1200, 2);

	goStraightCmPID_lib(163, 40, 60, MOVE_BACKWARD, 
							  3500, 1);
	
	turnDegreesPID_lib(315, ON_SPOT_TURN, 127, 
	                   CLOCKWISE, 
							 1200, 2);

	intakeSpeed = 0;

	displayMessage("fifth load");
	shoot(3);

	shooter_level = 2;

	flyWheelSpeed = 120;

	turnDegreesPID_lib(42, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE, 
							 1200, 2);

    intakeSpeed = -127;

	displayMessage("getting stacked discs");
	goStraightCmPID_lib(60, 42, 100, MOVE_BACKWARD, 
							  1400, 1);
	goStraightCmPID_lib(53, 42, 45, MOVE_BACKWARD, 
							  2200, 1);
	turnDegreesPID_lib(352, ON_SPOT_TURN, 127, 
	                   CLOCKWISE, 
							 1200, 2);
	
	displayMessage("sixth load");
	shoot(3);

	flyWheelSpeed = 120;

	turnDegreesPID_lib(318, ON_SPOT_TURN, 127, 
	                   CLOCKWISE, 
							 1200, 2);

	goStraightCmPID_lib(40, 318, 100, MOVE_BACKWARD, 
							  2500, 1);
	goStraightCmPID_lib(45, 318, 40, MOVE_BACKWARD, 
							  2500, 1);

	turnDegreesPID_lib(84, ON_SPOT_TURN, 127, 
	                   COUNTER_CLOCKWISE, 
							 1200, 2);

	displayMessage("seventh load");
	shoot(3);

	flyWheelSpeed = 0;

	displayMessage("go to endgame position");

	// turnDegreesPID_lib(90, ON_SPOT_TURN, 127, 
	//                    CLOCKWISE,
	// 						 1000, 1);

	goStraightCmPID_lib(53, 85, 100, MOVE_BACKWARD, 
							  2000, 1);
	turnDegreesPID_lib(45, ON_SPOT_TURN, 127, 
	                   CLOCKWISE,
							 1000, 2);

	displayMessage("end game!");
	delay(300);
	endgameState = true;
	delay(300);
	endgameState = false;

}

void auto_fn(int type){
    switch (type) {
	case LEFT_5:
        auton_left_start(LEFT_5);
		break;
	case LEFT_6:
        auton_left_start(LEFT_6);
		break;
    case SOLO_SIX:
        auton_left_start(SOLO_SIX);
	    break;
	case RIGHT_5:
        auton_right_start(RIGHT_5);
		break;
    case AUTON_SKILL:	
		auton_skills();
	    break;    
    }
}
