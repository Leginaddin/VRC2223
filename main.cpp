#include "main.h"
#include "controller.h"
#include "math.h"
#include "pros/motors.h"
#include "pros/rtos.h"
#include <cmath>

using namespace pros;

pros::Motor left_front_motor(LEFT_FRONT_DRIVE_MOTOR_PORT,
                             pros::E_MOTOR_GEARSET_36, true,
                             pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor left_back_motor(LEFT_BACK_DRIVE_MOTOR_PORT,
                            pros::E_MOTOR_GEARSET_36, true,
                            pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor right_front_motor(RIGHT_FRONT_DRIVE_MOTOR_PORT,
                              pros::E_MOTOR_GEARSET_36, false,
                              pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor right_back_motor(RIGHT_BACK_DRIVE_MOTOR_PORT,
                             pros::E_MOTOR_GEARSET_36, false,
                             pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor intake_motor(INTAKE_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false,
                         pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor intake_motor2(INTAKE2_MOTOR_PORT,
                                 pros::E_MOTOR_GEARSET_06, true,
                                 pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor left_flywheel_motor(LEFT_FLYWHEEL_MOTOR_PORT,
                                pros::E_MOTOR_GEARSET_18, false,
                                pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor arm_motor(SHOOTER_ARM_MOTOR_PORT, pros::E_MOTOR_GEARSET_18, true,
                      pros::E_MOTOR_ENCODER_DEGREES);

// sensor definitions //
pros::ADIEncoder Y_encoder1(Y1_ENCODER_TOP_PORT, Y1_ENCODER_BOTTOM_PORT, true);
pros::ADIEncoder Y_encoder2(Y2_ENCODER_TOP_PORT, Y2_ENCODER_BOTTOM_PORT, false);
pros::ADIEncoder X_encoder(X_ENCODER_TOP_PORT, X_ENCODER_BOTTOM_PORT, false);
pros::ADIPort touch_sensor(TOUCH_SENSOR_PORT, pros::E_ADI_ANALOG_IN);
pros::Imu inertial_sensor(INERTIAL_SENSOR_PORT);
pros::Optical optical_sensor_right(OPTICAL_SENSOR_PORT); // detect rollor color
pros::Optical optical_sensor_left(OPTICAL_SENSOR_PORT_LEFT);
pros::Controller master(CONTROLLER_MASTER);
pros::ADIDigitalOut loader_piston(LOADER_PNEUMATIC_PORT);
pros::ADIDigitalOut endgame_piston(ENDGAME_PNEUMATIC_PORT);
pros::Vision front_vision(11);

Hardware robot{left_front_motor, left_back_motor,      right_front_motor,
               right_back_motor, inertial_sensor,      intake_motor,intake_motor2,
               arm_motor,        left_flywheel_motor,  
               X_encoder,        Y_encoder1,           Y_encoder2,
               touch_sensor,     optical_sensor_right, optical_sensor_left,
               master, loader_piston};

double vision_head = BY_PASS_VALUE; // not in use
bool isflyWheelIdle =true;
double flyWheelSpeed = 0;    // target fly wheel speed
double pre_flyWheelSpeed = 0;    // previous set fly wheel speed
double actual_flyWheelSpeed = 0;    // actual fly wheel speed
double intakeSpeed = 0;
double pre_intakeSpeed = 0;
int shooter_level = 1;
int pre_shooter_level = 1;
bool indexerState = false;
bool pre_indexerState = false;
bool endgameState = false;
bool pre_endgameState = false;
const int shoot_level_degree[4] = {0, 236, 236, 700};
const int shoot_level_flywheel_speed[4] = {140, 120, 105, 110};

void action_control_fn(void *param) {

  while (true) {
    if(flyWheelSpeed!=pre_flyWheelSpeed){
      pre_flyWheelSpeed = flyWheelSpeed;
      left_flywheel_motor.move_velocity(flyWheelSpeed);
      actual_flyWheelSpeed = left_flywheel_motor.get_actual_velocity();
    }

    if(intakeSpeed!=pre_intakeSpeed){
      pre_intakeSpeed = intakeSpeed;
      intake_motor.move(intakeSpeed);
      intake_motor2.move(intakeSpeed);
    }

    if(shooter_level!=pre_shooter_level){
      pre_shooter_level = shooter_level;
      arm_motor.move_absolute(shoot_level_degree[shooter_level-1], 127);
    }

    if(indexerState!=pre_indexerState){
      pre_indexerState = indexerState;
      loader_piston.set_value(indexerState);
    }

    if(endgameState!=pre_endgameState){
      pre_endgameState = endgameState;
      endgame_piston.set_value(endgameState);
    }

    pros::delay(10);
  }
}
void fw_controller_fn( void *param)
{
    //global variable flyWheelSpeed; this is target flywheel speed
    double rpm_error = 0 ;
	  left_flywheel_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    while (true) {
      actual_flyWheelSpeed = left_flywheel_motor.get_actual_velocity();
      rpm_error = flyWheelSpeed - actual_flyWheelSpeed;
      if(pre_flyWheelSpeed != flyWheelSpeed){
        //set new speed
        if(getSign(flyWheelSpeed - pre_flyWheelSpeed) == getSign(flyWheelSpeed - actual_flyWheelSpeed)){
          //not reach target velocity
          if(rpm_error > 0){
            left_flywheel_motor.move(127);
          }else{
            left_flywheel_motor.move(0);
          }
          pros::delay(10);
        }else{
          //reaching target
          pre_flyWheelSpeed = flyWheelSpeed ;
        }
      }else{
        //already reach target velocity
        left_flywheel_motor.move_velocity(flyWheelSpeed);
        pros::delay(10);
      }
    }
}
// Intake Programming
void intake_control_fn(void *param) {
  int buttonUp = 0;
  int buttonStateUp = 0;
  int buttonDown = 0;
  int buttonRight = 0;
  while (true) {
    // Intake Toggle
    if (master.get_digital(DIGITAL_UP) == 1 && buttonUp == 0 &&
        buttonStateUp == 0) {
      intakeSpeed = -127;
      buttonUp = 1;
      buttonStateUp = 1;
    } else if (master.get_digital(DIGITAL_UP) == 1 && buttonUp == 1 &&
               buttonStateUp == 0) {
      intakeSpeed = 0;
      buttonUp = 0;
      buttonStateUp = 1;

      // Outtake Toggle
    } else if (master.get_digital(DIGITAL_DOWN) == 1 && buttonDown == 0 &&
               buttonStateUp == 0) {
      intakeSpeed = 127;
      buttonDown = 1;
      buttonStateUp = 1;
    } else if (master.get_digital(DIGITAL_DOWN) == 1 && buttonDown == 1 &&
               buttonStateUp == 0) {
      intakeSpeed = 0;
      buttonDown = 0;
      buttonStateUp = 1;

    } else if (master.get_digital(DIGITAL_RIGHT) == 1 && buttonRight == 0 &&
               buttonStateUp == 0) {
      intakeSpeed = -70;
      buttonRight = 1;
      buttonUp = 1;
      buttonStateUp = 1;

    } else if (master.get_digital(DIGITAL_RIGHT) == 1 && buttonRight == 1 &&
               buttonStateUp == 0) {
      intakeSpeed = -127;
      buttonRight = 0;
      buttonUp = 1;
      buttonStateUp = 1;

      // Not Button Pressed
    } else if (master.get_digital(DIGITAL_UP) == 0 &&
               master.get_digital(DIGITAL_DOWN) == 0 &&
               master.get_digital(DIGITAL_RIGHT) == 0) {
      buttonStateUp = 0;
    }
    pros::delay(20);
  }
}
// Shooter Angle Programming
void arm_control_fn(void *param) {
  long delay_time = 500;
  bool buttonL1 = false;
  bool buttonL2 = false;
  while (true) {
    // Moving Up Through Levels
    if (master.get_digital(DIGITAL_L1) == 1 && !buttonL1) {
		  buttonL1 = true;
      if (shooter_level == 1) {
        shooter_level = 3;
        delay(delay_time);
      } else if (shooter_level == 3) {
        shooter_level = 4;
        delay(delay_time);
      }
      flyWheelSpeed = shoot_level_flywheel_speed[shooter_level-1] * (isflyWheelIdle?0.5:1);


      // Moving Down Through Levels
    } else if (master.get_digital(DIGITAL_L2) == 1 && !buttonL2) {
  		buttonL2 = true;
      if (shooter_level == 4) {
        shooter_level = 3;
        delay(delay_time);
      } else if (shooter_level == 3) {
        shooter_level = 1;
        delay(delay_time);
      }
      flyWheelSpeed = shoot_level_flywheel_speed[shooter_level-1] * (isflyWheelIdle?0.5:1);
      // Nothing Pressed
    } else if(master.get_digital(DIGITAL_L1) == 0 && master.get_digital(DIGITAL_L2) == 0){
      buttonL1 = false;
      buttonL2 = false;
    }
    pros::delay(20);
  }
}

// toggle flywheel full/half speed, default full speed state 
void flywheel_control_fn(void *param) {
  bool buttonR2 = false;
  while (true) {
    // Shooter On/Off
    if (master.get_digital(DIGITAL_R2) == 1 && !buttonR2 ) { 
      buttonR2 = true;
      isflyWheelIdle = !isflyWheelIdle;
      flyWheelSpeed = shoot_level_flywheel_speed[shooter_level-1] * (isflyWheelIdle?0.5:1);

    } else if (master.get_digital(DIGITAL_R2) == 0) {
      buttonR2 = false;
    }
    pros::delay(10);
  }
}
// Indexer Programming
void loader_control_fn(void *param) {
  while (true) {
    if (master.get_digital(DIGITAL_R1) == 1) {
      indexerState = true;
      delay(75);
      indexerState = false;
      delay(75);
    }
    pros::delay(10);
  }
}

// EndGame Programming
void endgame_control_fn(void *param) {
  int buttonb = 0;
  while (true) {
    if (master.get_digital(DIGITAL_A) == 1 &&
        master.get_digital(DIGITAL_LEFT) == 1 && buttonb == 0) {
      buttonb = 1;
      endgameState = true;
      delay(500);
      endgameState = false;
    } else {
      buttonb = 0;
    }
    delay(10);
  }
}
void drive_control_fn(void *param) {

  flyWheelSpeed = shoot_level_flywheel_speed[1];
  double forward;
  double turn;
  DriveSpeedConfig speed_con;

  while (true) {
    forward = master.get_analog(ANALOG_LEFT_Y);
    turn = master.get_analog(ANALOG_RIGHT_X);
    if(vision_head != BY_PASS_VALUE){
      turn= turn + vision_head;
    }
    speed_con = assignDriveSpeed(forward + turn, forward - turn, forward + turn,
                                 forward - turn);
    speed_con = proportional_projection_one_speed_config(speed_con, 127);

		set_drive_motor_speed(speed_con);


    // // test odometry
    // if (master.get_digital(DIGITAL_B) == 1 ) {
    //     updatePosition(POSITION_UPDATE_XY, HOME_RED_1.getX(), HOME_RED_1.getY());
    //     inertial_sensor.tare();
    //     delay(500);
    // }
    // if (master.get_digital(DIGITAL_LEFT) == 1 ) {
    //     turnToPointPID_lib(GOAL_RED, 127, 3, 0, 5, 1000, 2); 
    // }
    // if (master.get_digital(DIGITAL_RIGHT) == 1 ) {
    //     turnToPointPID_lib(GOAL_BLUE, 127, 3, 0, 5, 1000, 2); 
    // }
    // if (master.get_digital(DIGITAL_DOWN) == 1 ) {
    //     turnToPointPID_lib(HOME_RED_1, 127, 2.5, 0, 5, 1000, 1); 
    //     goStraightPointPID_lib(HOME_RED_1, 127, MOVE_FORWARD, 2.5, 0, 0, 0.4, 0, 5, 5000,1);
    //     turnToPointPID_lib(Point(robotPosition.getX(),robotPosition.getY()+100), 127, 2, 0, 35, 1000, 1); 
    // }
    // if (master.get_digital(DIGITAL_UP) == 1 ) {
    //     turnToPointPID_lib(HOME_BLUE_1, 127, 2.5, 0, 5, 1000, 1); 
    //     goStraightPointPID_lib(HOME_BLUE_1, 127, MOVE_FORWARD, 2.5, 0, 0, 0.4, 0, 5, 5000,1);
    //     turnToPointPID_lib(Point(robotPosition.getX(),robotPosition.getY()+100), 127, 2.5, 0, 5, 1000, 1); 
    // }
   
    delay(10);
  }
}
void vision_control_fn(void *param) {
  vision_object_s_t closest_goal;
  front_vision.set_auto_white_balance(1);
  front_vision.set_exposure(30);
  while (true) {
    closest_goal = front_vision.get_by_sig(0, 2);
    if (closest_goal.x_middle_coord < 300 && closest_goal.width > 20) {
      vision_head = (closest_goal.x_middle_coord - 150) / 2;

    } else {
      vision_head = BY_PASS_VALUE;
    }
    pros::delay(10);
  }
}
void LV_menu(void *param) // this is the menu for pid debugging
{
    static lv_style_t style;

    /*Create a style for the chart*/
    lv_style_copy(&style, &lv_style_pretty);
    style.body.shadow.width = 1;
    style.body.shadow.color = LV_COLOR_BLACK;
    style.line.color = LV_COLOR_ORANGE;

    lv_obj_t * chart;
    chart = lv_chart_create(lv_scr_act(), NULL);
    lv_obj_set_size(chart, 480, 240); // the default brain size is 480 * 240
    lv_obj_set_style(chart, &style);
    lv_obj_align(chart, NULL, LV_ALIGN_IN_LEFT_MID, 0, 0);
    lv_chart_set_type(chart, LV_CHART_TYPE_LINE);
    lv_chart_set_series_opa(chart, LV_OPA_100);
    lv_chart_set_series_width(chart, 2);
    lv_chart_set_series_darking(chart, LV_OPA_MIN);
    lv_chart_set_range(chart, 0, 3600);
    lv_chart_set_div_line_count(chart, 0, 0);
    lv_chart_set_point_count(chart, 4000);
    /*Add two data series*/
    lv_chart_set_div_line_count(chart, 5, 0);

    lv_chart_series_t * ser1 = lv_chart_add_series(chart, LV_COLOR_BLUE);

    lv_chart_refresh(chart); /*Required after direct set*/

    int cnt = 0;
    while(true)
    {
        lv_task_handler();
        if (cnt <= 4000)
        {
            ser1->points[cnt] = actual_flyWheelSpeed;
            cnt += 1;
            lv_chart_refresh(chart);
        }
        else
        {
            for (int i = 0; i < 4000; i++)
                ser1->points[i] = 0;
            cnt = 0;
        }
        lv_chart_refresh(chart);
        pros::delay(10);
    }
}

void initialize() {
  pros::lcd::initialize();
  pros::lcd::set_text(1, "Hello I am new Danny!");

  intake_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  intake_motor2.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  arm_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  left_flywheel_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);

  left_front_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
  left_back_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
  right_front_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);
  right_back_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);

  sys_initial_robot_heading = 90;
  inertial_sensor.reset(true);
  pros::delay(3000);
  inertial_sensor.tare();

  pros::Task action_controller(action_control_fn);
  //pros::Task position_tracer(position_trace_fn);
  // pros::Task vision_controller(vision_control_fn);
  //pros::Task LittleVGL(LV_menu);
  //lv_init();

}

void disabled() {}
void competition_initialize() {}
void autonomous() {
  intake_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  intake_motor2.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  arm_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  left_flywheel_motor.set_brake_mode(E_MOTOR_BRAKE_COAST);

  left_front_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  left_back_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  right_front_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  right_back_motor.set_brake_mode(E_MOTOR_BRAKE_BRAKE);

  isflyWheelIdle = false; 

  //from 2 tile start ****
  //RIGHT_5, with 2 preload discs.

  //from 3 tile start ****
  //SOLO_SIX --- with no preload !!!
  //LEFT_6 --- with 2 preload discs.
  //LEFT_5 --- with 2 preload discs.

  //skills ****
  //AUTON_SKILLS
  auto_fn(AUTON_SKILLS); 
}

void opcontrol() {
//to find out best kp kd for this robot
//  testKp(8, 1);
//testKd(15, 1, 127); 
//testDistanceKd(4,0.2,127);
  pros::Task flywheel_controller(flywheel_control_fn);
  pros::Task intake_controller(intake_control_fn);
  pros::Task arm_controller(arm_control_fn);
  pros::Task loader_controller(loader_control_fn);
  pros::Task endgame_controller(endgame_control_fn);
  pros::Task drive(drive_control_fn, (void *)"PROS", TASK_PRIORITY_DEFAULT,
                   TASK_STACK_DEPTH_DEFAULT, "drive control");
  while (true) {
    pros::lcd::print(0, "RF:%.1f-RB:%.1f", right_front_motor.get_temperature(),
                     right_back_motor.get_temperature());
    pros::lcd::print(1, "LF:%.1f-LB:%.1f", left_front_motor.get_temperature(),
                     left_back_motor.get_temperature());
    pros::lcd::print(2, "RShooter:%.1f",
                     left_flywheel_motor.get_temperature());
    pros::lcd::print(3, "Intake:%.1f-Intake2:%.1f", intake_motor2.get_temperature());
    pros::delay(20);
  }
}