#include "controller.h"
#include "math.h"

using namespace pros;

#define VISION_GUIDE 1
#define INERTIAL_GUIDE 2

#define ROBOT_INITIAL_X 0
#define ROBOT_INITIAL_Y 0

#define DEBUG_DISPLAY_MASSAGE_OFF 0
#define DEBUG_DISPLAY_MASSAGE_ON 1

#define ROBOT_INITIAL_HEADING 90

#define SELECTION_AUTO 0
#define SELECTION_DRIVE 1

///////////////////////////////////////////

int sys_display_info_terminal = DEBUG_DISPLAY_MASSAGE_ON;

// This variable defines the drifting angle during the period
// after Inertial sensor reset in Initialization() and before the starting of
// auton.
double sys_initial_to_auton_drifting = 0;
double sys_initial_robot_heading = 90;

// the following variables are used by position_trace_fn()
Point robotPosition = {0, 0};
Point HOME_RED_1 = {91.5, 30.5};
Point HOME_RED_1_I = {30.5, 91.5};
Point HOME_BLUE_1 = {268.5, 335.5};
Point HOME_BLUE_1_I = {335.5, 268.5};
Point GOAL_RED = {50, 315};
Point GOAL_BLUE = {315, 50};
Point SHOOT_RED_LEFT = {61, 183};
Point SHOOT_RED_CENTER = {152.4, 213.4};
Point SHOOT_RED_RIGHT = {275, 335};
Point RED_LEFT = {91.5, 152.5};
Point RED_RIGHT = {213.4, 274.5};
Point FIELD_CENTER = {183, 183};

bool xyUpdatePermitted;

void waitForTouch() {
  while (true) {
    if (robot.masterLib.get_digital(DIGITAL_X) == 1) {
      break;
    }

    // if (robot.touch_sensorLib.get_value() <= 6)
    // {
    //   break;
    // }
    pros::delay(10);
  }
}

void set_drive_motor_speed(DriveSpeedConfig speedCon) {
  robot.leftFrontMotorLib.move(speedCon.leftFrontMotorSpeed);
  robot.leftBackMotorLib.move(speedCon.leftBackMotorSpeed);
  robot.rightFrontMotorLib.move(speedCon.rightFrontMotorSpeed);
  robot.rightBackMotorLib.move(speedCon.rightBackMotorSpeed);
}

void set_drive_motor_speed_zero() {
  robot.leftFrontMotorLib.move(0);
  robot.rightFrontMotorLib.move(0);
  robot.leftBackMotorLib.move(0);
  robot.rightBackMotorLib.move(0);
}

double get_robot_heading_lib() {
  return 0 - robot.inertialSensorLib.get_rotation() +
         sys_initial_robot_heading - sys_initial_to_auton_drifting;
}

double get_robot_heading_radians_lib() {
  return ((0 - robot.inertialSensorLib.get_rotation() +
           sys_initial_robot_heading - sys_initial_to_auton_drifting) /
          (180 / 3.1415926));
}
void displayPosition(){
  if (sys_display_info_terminal == DEBUG_DISPLAY_MASSAGE_ON)
  {
    std::cout << get_robot_heading_lib() << "(" <<robotPosition.x <<"," <<robotPosition.y <<")" << std::endl;
  }
}
void displayMessage(std::string msg){
  if (sys_display_info_terminal == DEBUG_DISPLAY_MASSAGE_ON)
  {
    std::cout << msg << std::endl;
  }
}

double convert_target_to_relative_angle_lib(double currentRelativeHeading,
                                            double targetHeading) {
  double targetRelativeHeading;
  double tmp = abs_double(getNormalizedAngle(targetHeading) -
                          getNormalizedAngle(currentRelativeHeading));
  // always follow the smallest angle from currentHeading to
  // targetRelativeHeading.
  if (tmp <= 180) {
    if (getNormalizedAngle(currentRelativeHeading) <=
        getNormalizedAngle(targetHeading)) {
      targetRelativeHeading = currentRelativeHeading + tmp;
    } else {
      targetRelativeHeading = currentRelativeHeading - tmp;
    }
  } else {
    if (getNormalizedAngle(currentRelativeHeading) <=
        getNormalizedAngle(targetHeading)) {
      targetRelativeHeading = currentRelativeHeading - (360 - tmp);
    } else {
      targetRelativeHeading = currentRelativeHeading + (360 - tmp);
    }
  }
  return targetRelativeHeading;
}

/***********************************************************************************************
 * double convert_to_relative_angle_by_turn_direction_lib(double
 *currentRelativeHeading, double targetHeading, int turnDirection){ Calculate
 *the targetHeading relative to the currentHeading angle. This function
 *maintains the property: if turn clockwise, currentRelativeHeading >
 *target_to_relative_angle. If turn counter_clockwise, currentRelativeHeading <
 *target_to_relative_angle. double currentRelativeHeading: the current angle of
 *the robot, this angle is based on the defined coordinate system and is not
 *normalized. double targetHeading: this angle can be normalized or not
 *normalized. int turnDirection: either CLOCKWISE or COUNTER_CLOCKWISE return:
 *relative target angle to the currentHeading angle.
 ***********************************************************************************************/
double convert_to_relative_angle_by_turn_direction_lib(
    double currentRelativeHeading, double targetHeading, int turnDirection) {
  double targetRelativeHeading;
  double normalTarget = getNormalizedAngle(targetHeading); // 0 <= angle < 360
  double normalCurrent =
      getNormalizedAngle(currentRelativeHeading); // 0 <= angle < 360
  double diff = abs_double(normalTarget - normalCurrent);

  if (turnDirection == CLOCKWISE) {
    if (normalTarget <= normalCurrent) {
      targetRelativeHeading = currentRelativeHeading - diff;
    } else {
      targetRelativeHeading = currentRelativeHeading - (360 - diff);
    }
  }

  else if (turnDirection == COUNTER_CLOCKWISE) {
    if (normalTarget >= normalCurrent) {
      targetRelativeHeading = currentRelativeHeading + diff;
    } else {
      targetRelativeHeading = currentRelativeHeading + (360 - diff);
    }
  }

  else if (turnDirection == TURN_SMALLEST_ANGLE) {
    targetRelativeHeading = convert_target_to_relative_angle_lib(
        currentRelativeHeading, targetHeading);
  }

  else {
    targetRelativeHeading = 0;
  }

  return targetRelativeHeading;
}
double get_Y_encoder_value_lib() {
  return (double(robot.y_left_encoderLib.get_value() +
                 robot.y_right_encoderLib.get_value())) /
         2.0;
  // return (double (robot.leftBackMotorLib.get_position() +
  // robot.rightBackMotorLib.get_position())) / 2.0;
}

/***************************************************************************************************************
 * void goStraightCmPID()
 *
 * This function is based on the defined coordinate system.
 *
 * float cmDistance (any cm, preferably do not use decimals but there just in
 *case) float robotHeading (can use a global variable as the parametre that
 *changes after every turn; should be the intended heading of a turn) int
 *robotSpeed (from 1-127 ALWAYS POSITIVE, also can be 1-254) int robotDirection
 *(1 or MOVE_FORWARD = forward, -1 MOVE_BACKWARD = backward)
 ******************************************************************************************************************/
void goStraightPointPID_lib(Point target, int maxPower, int robotDirection,
                            double headingKP, double headingKI,
                            double headingKD, double distanceKP,
                            double distanceKI, double distanceKD,
                            long timeoutMili, int exitConditionExpectedPasses) {

  long startingTime = pros::millis();
  long endTime = startingTime + timeoutMili; // timeout calculation
  long enterTime;
  long currentTime;
  long previousTime = 0;
  long substitutedTime;
  long delayTime = 10; // standardize time per cycle of while loop (so that kD
                       // is actually rate and not arbitrary)

  int max_speed = maxPower / 3;
  int count = 1;

  double currentEncoderError =
      distanceToDegrees(robotPosition.getLength(target)) * robotDirection;
  double previousEncoderError = currentEncoderError;
  double currentHeading = get_robot_heading_lib();
  double priorHeading = currentHeading;

  double temp = getNormalizedAngle(
      robotPosition.getHeadingToPoint_Degree(target) - currentHeading);
  double currentHeadingError =
      robotDirection == MOVE_BACKWARD
          ? getClosestAngle(getClosestAngle(temp) + 180)
          : getClosestAngle(temp);
  double headingChange = 0;
  double accumulatedHeadingError = 0;
  double accumulatedEncoderError = 0;

  double distanceProportionalCorrection = 0;
  double distanceIntegralCorrection = 0;
  double distanceDerivativeCorrection = 0;
  double totalDistanceCorrection = 0;

  double headingProportionalCorrection = 0;
  double headingIntegralCorrection = 0;
  double headingDerivativeCorrection = 0;
  double totalHeadingCorrection = 0;

  DriveSpeedConfig distanceSpeedConfig;
  DriveSpeedConfig headingSpeedConfig;
  DriveSpeedConfig totalSpeedConfig;

  while (true) {
    count++;
    max_speed = maxPower / 3 + maxPower * 2 / 3 * count / 10;
    max_speed = (int)truncateNumber(max_speed, maxPower);

    enterTime = pros::millis();
    currentHeading = get_robot_heading_lib();

    currentEncoderError =
        distanceToDegrees(robotPosition.getLength(target)) * robotDirection;
    if (abs_double(currentEncoderError) > abs_double (previousEncoderError)
      && abs_double(currentEncoderError) < distanceToDegrees(5)
  ) {
      // the robot stops when pass by within 5cm of the target
      set_drive_motor_speed_zero();
      displayMessage("Go to point STOP by exit condition---");
      break;
    } else if (pros::millis() >= endTime) {
      set_drive_motor_speed_zero();
      displayMessage("Go to point STOP by timeout---");
      break;
    }
    // HEADING CORRECTION//
    // if distance >10cm calculate heading; if within 10cm, use heading at 10cm,
    // to prevent overshoot.
    if (abs_double(currentEncoderError) > distanceToDegrees(10)) {
      temp = getNormalizedAngle(robotPosition.getHeadingToPoint_Degree(target) -
                                currentHeading);
      currentHeadingError = robotDirection == MOVE_BACKWARD
                                ? getClosestAngle(getClosestAngle(temp) + 180)
                                : getClosestAngle(temp);
    } else {
      currentHeadingError = 0;
    }
    headingProportionalCorrection = currentHeadingError * headingKP;
    // Integral
    accumulatedHeadingError = currentHeadingError + accumulatedHeadingError;
    headingIntegralCorrection = accumulatedHeadingError * headingKI;
    // Derivative
    headingChange = currentHeading - priorHeading;
    headingDerivativeCorrection = headingChange * headingKD;
    // all
    totalHeadingCorrection = headingProportionalCorrection +
                             headingIntegralCorrection -
                             headingDerivativeCorrection;
    totalHeadingCorrection = truncateNumber(totalHeadingCorrection, max_speed);

    // DISTANCE CORRECTION//
    // kP//
    distanceProportionalCorrection =
        currentEncoderError * distanceKP; // simple proportional calculation
    // kI//
    accumulatedEncoderError = accumulatedEncoderError + currentEncoderError;
    distanceIntegralCorrection = accumulatedEncoderError * distanceKI;
    // kD//
    distanceDerivativeCorrection =
        (currentEncoderError - previousEncoderError) *
        distanceKD; // error difference in 2 measurements * the kD.
    totalDistanceCorrection =
        distanceProportionalCorrection + distanceIntegralCorrection +
        distanceDerivativeCorrection; // sum of the 2 corrections
    totalDistanceCorrection =
        truncateNumber(totalDistanceCorrection, max_speed);

    distanceSpeedConfig =
        assignDriveSpeed(totalDistanceCorrection, totalDistanceCorrection,
                         totalDistanceCorrection, totalDistanceCorrection);

    headingSpeedConfig =
        assignDriveSpeed(0 - totalHeadingCorrection, totalHeadingCorrection,
                         0 - totalHeadingCorrection, totalHeadingCorrection);

    totalSpeedConfig = proportional_projection_two_speed_config(
        distanceSpeedConfig, headingSpeedConfig, max_speed);
    set_drive_motor_speed(totalSpeedConfig);

    priorHeading = currentHeading; // resets the heading for next loop
    previousEncoderError = currentEncoderError;
    previousTime = currentTime;

    substitutedTime = pros::millis() - enterTime;
    pros::delay(
        delayTime -
        substitutedTime); // the targeted delay time needs to be consistent
                          // every loop by finding how long the execution within
                          // the loop took and then subtracting that from the
                          // preferred delay time
  }
  displayPosition();
}
/***************************************************************************************************************
 * void goStraightCmPID()
 *
 * This function is based on the defined coordinate system.
 *
 * float cmDistance (any cm, preferably do not use decimals but there just in
 *case) float robotHeading (can use a global variable as the parametre that
 *changes after every turn; should be the intended heading of a turn) int
 *robotSpeed (from 1-127 ALWAYS POSITIVE, also can be 1-254) int robotDirection
 *(1 or MOVE_FORWARD = forward, -1 MOVE_BACKWARD = backward)
 ******************************************************************************************************************/
void goStraightCmPID_lib(double cmDistance, double robotHeadingLib,
                         int maxPower, int robotDirection, double headingKP,
                         double headingKI, double headingKD, double distanceKP,
                         double distanceKI, double distanceKD, long timeoutMili,
                         int exitConditionExpectedPasses) {

  long startingTime = pros::millis();
  long endTime = startingTime + timeoutMili; // timeout calculation
  long enterTime;
  long currentTime;
  long previousTime = 0;
  long substitutedTime;
  long delayTime = 10; // standardize time per cycle of while loop (so that kD
                       // is actually rate and not arbitrary)

  int max_speed = maxPower / 3;
  int count = 1;

  double startingEncoder = get_Y_encoder_value_lib();
  double currentEncoderError =
      cmDistance / (ENCODER_CIRCUMFERENCE_CM)*360 * robotDirection;
  double previousEncoderError = currentEncoderError;
  double targetEncoderDegrees = currentEncoderError + startingEncoder;
  //    std::cout << "target---------" << targetEncoderDegrees << std::endl;

  double currentEncoder = get_Y_encoder_value_lib();

  double currentHeading = get_robot_heading_lib();
  robotHeadingLib =
      convert_target_to_relative_angle_lib(currentHeading, robotHeadingLib);
  double priorHeading = currentHeading;
  double currentHeadingError = 0;
  double headingChange = 0;
  double accumulatedHeadingError = 0;
  double accumulatedEncoderError = 0;

  double distanceProportionalCorrection = 0;
  double distanceIntegralCorrection = 0;
  double distanceDerivativeCorrection = 0;
  double totalDistanceCorrection = 0;

  double headingProportionalCorrection = 0;
  double headingIntegralCorrection = 0;
  double headingDerivativeCorrection = 0;
  double totalHeadingCorrection = 0;

  long exitConditionPasses = 0; // number of times the PID caused the robot to
                                // go over the target distance

  DriveSpeedConfig distanceSpeedConfig;
  DriveSpeedConfig headingSpeedConfig;
  DriveSpeedConfig totalSpeedConfig;

  while (true) {
    count++;
    max_speed = maxPower / 3 + maxPower * 2 / 3 * count / 10;
    max_speed = (int)truncateNumber(max_speed, maxPower);

    enterTime = pros::millis();
    currentHeading = get_robot_heading_lib();
    currentEncoder = get_Y_encoder_value_lib();
    //        std::cout << "encoder=" << currentEncoder << std::endl;

    currentEncoderError = targetEncoderDegrees - currentEncoder;
    if (currentEncoderError == 0) {
      exitConditionPasses++;
    } else if (previousEncoderError > 0 &&
               currentEncoderError < 0) { // uses error to tell how close the
                                          // robot is to the target
      exitConditionPasses++;
    } else if (currentEncoderError > 0 && previousEncoderError < 0) {
      exitConditionPasses++;
    }

    if (exitConditionPasses >=
        exitConditionExpectedPasses) { // this will determine the number of
                                       // times you want the bot to cross the
                                       // target line
      //        pros::lcd::print(3, "exit by pass number"); // distance reached
      //        multiple times
      set_drive_motor_speed_zero();
      displayMessage( "go straight STOP by exit condition---");
      break;
    } else if (pros::millis() >= endTime) {
      set_drive_motor_speed_zero();
      displayMessage( "go straight STOP by timeout---");
      break;
    }
    // HEADING CORRECTION//
    currentHeadingError =
        robotHeadingLib -
        currentHeading; // finds the diff between current and target heading
    headingProportionalCorrection = currentHeadingError * headingKP;

    accumulatedHeadingError = currentHeadingError + accumulatedHeadingError;
    headingIntegralCorrection = accumulatedHeadingError * headingKI;
    // Derivative
    headingChange = currentHeading - priorHeading;
    headingDerivativeCorrection = headingChange * headingKD;
    // all
    totalHeadingCorrection = headingProportionalCorrection +
                             headingIntegralCorrection -
                             headingDerivativeCorrection;
    totalHeadingCorrection = truncateNumber(totalHeadingCorrection, max_speed);
    priorHeading = currentHeading; // resets the heading for next loop

    // DISTANCE CORRECTION//
    // kP//
    distanceProportionalCorrection =
        currentEncoderError * distanceKP; // simple proportional calculation
    // kI//
    accumulatedEncoderError = accumulatedEncoderError + currentEncoderError;
    distanceIntegralCorrection = accumulatedEncoderError * distanceKI;
    // kD//
    distanceDerivativeCorrection =
        (currentEncoderError - previousEncoderError) *
        distanceKD; // error difference in 2 measurements * the kD.
    totalDistanceCorrection =
        distanceProportionalCorrection + distanceIntegralCorrection +
        distanceDerivativeCorrection; // sum of the 2 corrections
    totalDistanceCorrection =
        truncateNumber(totalDistanceCorrection, max_speed);

    distanceSpeedConfig =
        assignDriveSpeed(totalDistanceCorrection, totalDistanceCorrection,
                         totalDistanceCorrection, totalDistanceCorrection);

    headingSpeedConfig =
        assignDriveSpeed(0 - totalHeadingCorrection, totalHeadingCorrection,
                         0 - totalHeadingCorrection, totalHeadingCorrection);

    totalSpeedConfig = proportional_projection_two_speed_config(
        distanceSpeedConfig, headingSpeedConfig, max_speed);
    set_drive_motor_speed(totalSpeedConfig);

    previousEncoderError = currentEncoderError;
    previousTime = currentTime;

    substitutedTime = pros::millis() - enterTime;
    pros::delay(
        delayTime -
        substitutedTime); // the targeted delay time needs to be consistent
                          // every loop by finding how long the execution within
                          // the loop took and then subtracting that from the
                          // preferred delay time
  }
  displayPosition();
}
void goStraightCmPID_lib(double cmDistance, double robotHeadingLib,
                         int maxPower, int robotDirection, long timeoutMili,
                         int exitConditionExpectedPasses) {

  goStraightCmPID_lib(cmDistance, robotHeadingLib, maxPower, robotDirection,
                      ROBOT_TURN_KP, 0, ROBOT_TURN_KD_1, ROBOT_LINER_KP, 0, ROBOT_LINER_KD,
                      timeoutMili, exitConditionExpectedPasses);
}
void turnToPointPID_lib(Point target) {
  double currentHeading = get_robot_heading_lib();
  double temp = getNormalizedAngle(
      robotPosition.getHeadingToPoint_Degree(target) - currentHeading);
  double currentHeadingError = getClosestAngle(temp);
  // pros::lcd::print(2, "x:%.1f",  target.getX() );
  // pros::lcd::print(3, "y:%.1f",  target.getY() );
  // pros::lcd::print(4, "line:%.1f",
  // robotPosition.getHeadingToPoint_Degree(target)); pros::lcd::print(5,
  // "error:%.1f", currentHeadingError);
  // waitForTouch();
  turnDegreesPID_lib(currentHeading + currentHeadingError, ON_SPOT_TURN, 127,
                     currentHeadingError > 0 ? COUNTER_CLOCKWISE : CLOCKWISE,
                     1000, 1);
}
void backTurnToPointPID_lib(Point target) {
  double currentHeading = get_robot_heading_lib();
  double temp = getNormalizedAngle(
      robotPosition.getHeadingToPoint_Degree(target) - currentHeading + 180);
  double currentHeadingError = getClosestAngle(temp);
  // pros::lcd::print(2, "x:%.1f",  target.getX() );
  // pros::lcd::print(3, "y:%.1f",  target.getY() );
  // pros::lcd::print(4, "line:%.1f",
  // robotPosition.getHeadingToPoint_Degree(target)); pros::lcd::print(5,
  // "error:%.1f", currentHeadingError);
  // waitForTouch();
  turnDegreesPID_lib(currentHeading + currentHeadingError, ON_SPOT_TURN, 127,
                     currentHeadingError > 0 ? COUNTER_CLOCKWISE : CLOCKWISE,
                     1000, 1);
}
/***********************************************************************************************************************************
 * This function is based on the defined coordinate system.
 *
 * turnType has 2 inputs, ONE_WHEEL_TURN_FORWARD, ONE_WHEEL_TURN_BACKWARD, and
 *ON_SPOT_TURN which will call for different PID values, the two wheel turn will
 *be a separate function and means 2 alternate values for powers PLEASE USE
 *ANYWHERE FROM 0 TO 360, the angle out of this range will be normalized into
 *this range turnDirection is CLOCKWISE or COUNTER_CLOCKWISE
 *************************************************************************************************************************************/
void turnToPointPID_lib(Point target, long maxPower, double headingKP,
                        double headingKI, double headingKD, long timeoutMili,
                        int exitConditionExpectedPasses) {
  double currentHeading = get_robot_heading_lib();
  double temp = getNormalizedAngle(
      robotPosition.getHeadingToPoint_Degree(target) - currentHeading);
  double currentHeadingError = getClosestAngle(temp);
  // pros::lcd::print(2, "x:%.1f",  target.getX() );
  // pros::lcd::print(3, "y:%.1f",  target.getY() );
  // pros::lcd::print(4, "line:%.1f",
  // robotPosition.getHeadingToPoint_Degree(target)); pros::lcd::print(5,
  // "error:%.1f", currentHeadingError);
  // waitForTouch();
  turnDegreesPID_lib(currentHeading + currentHeadingError, ON_SPOT_TURN,
                     maxPower,
                     currentHeadingError > 0 ? COUNTER_CLOCKWISE : CLOCKWISE,
                     timeoutMili, exitConditionExpectedPasses);
}

/***********************************************************************************************************************************
 * This function is based on the defined coordinate system.
 *
 * turnType has 2 inputs, ONE_WHEEL_TURN_FORWARD, ONE_WHEEL_TURN_BACKWARD, and
 *ON_SPOT_TURN which will call for different PID values, the two wheel turn will
 *be a separate function and means 2 alternate values for powers PLEASE USE
 *ANYWHERE FROM 0 TO 360, the angle out of this range will be normalized into
 *this range turnDirection is CLOCKWISE or COUNTER_CLOCKWISE
 *************************************************************************************************************************************/
void turnDegreesPID_lib(double targetHeadingLib, double turnType, long maxPower,
                        int turnDirection, double headingKP, double headingKI,
                        double headingKD, long timeoutMili,
                        int exitConditionExpectedPasses) {
  double startingHeading = get_robot_heading_lib();
  double targetHeading = convert_to_relative_angle_by_turn_direction_lib(
      startingHeading, targetHeadingLib, turnDirection);
  long startingTime = pros::millis();
  long endTime = startingTime + timeoutMili;

  double headingProportionalCorrection = 0;
  double headingIntegralCorrection = 0;
  double headingDerivativeCorrection = 0;
  double currentHeading = startingHeading;
  double priorHeading = startingHeading;
  double currentHeadingError = 0;
  double priorHeadingError = 0;
  double headingChange = 0;
  double accumulatedHeadingError = 0;

  long substitutedTime;
  long enterTime;
  long delayTime = 10;

  double totalHeadingCorrection = 0;
  double totalDistanceCorrection = 0;

  double leftMotorFinalPower = 0;
  double rightMotorFinalPower = 0;

  long exitConditionPasses = 0; // number of times the PID caused the robot to
                                // go over the target distance

  while (true) {
    currentHeading = get_robot_heading_lib();
    currentHeadingError = targetHeading - currentHeading;
    enterTime = pros::millis();

    if (currentHeadingError == 0) {
      exitConditionPasses++;
    } else if (priorHeadingError > 0 &&
               currentHeadingError < 0) { // uses error to tell how close the
                                          // robot is to the target
      exitConditionPasses++;
    } else if (currentHeadingError > 0 && priorHeadingError < 0) {
      exitConditionPasses++;
    }
    if (exitConditionPasses >=
        exitConditionExpectedPasses) { // this will determine the number of
                                       // times you want the bot to cross the
                                       // target line
      set_drive_motor_speed_zero();
      displayMessage( "Turn STOP by exit condition---");
      break;
    }
    else if (pros::millis() >= endTime) {
      set_drive_motor_speed_zero();
      displayMessage( "Turn STOP by timeout---");
      break;
    }
    // Proportional
    headingProportionalCorrection = currentHeadingError * headingKP;
    // Integral
    accumulatedHeadingError = currentHeadingError + accumulatedHeadingError;
    headingIntegralCorrection = accumulatedHeadingError * headingKI;
    // Derivative
    headingChange = currentHeading - priorHeading;
    headingDerivativeCorrection = headingChange * headingKD ;
    // all
    totalHeadingCorrection = headingProportionalCorrection +
                             headingIntegralCorrection -
                             headingDerivativeCorrection;
    priorHeading = currentHeading; // resets the heading for next loop
    priorHeadingError = currentHeadingError;

    if (totalHeadingCorrection >=
        maxPower) { // ensures the robot speed stays at the max power you set,
                    // it can exceed it if there needs to be heading correction
      totalHeadingCorrection = maxPower;
    }

    if (turnType == ONE_WHEEL_TURN_FORWARD) {
      if (turnDirection == COUNTER_CLOCKWISE) {
        leftMotorFinalPower = 0;
        rightMotorFinalPower = totalHeadingCorrection;
      } else if (turnDirection == CLOCKWISE) {
        leftMotorFinalPower = 0 - totalHeadingCorrection;
        rightMotorFinalPower = 0;
      }
    } else if (turnType == ONE_WHEEL_TURN_BACKWARD) {
      if (turnDirection == COUNTER_CLOCKWISE) {
        leftMotorFinalPower = 0 - totalHeadingCorrection;
        rightMotorFinalPower = 0;
      } else if (turnDirection == CLOCKWISE) {
        leftMotorFinalPower = 0;
        rightMotorFinalPower = totalHeadingCorrection;
      }
    } else if (turnType == ON_SPOT_TURN) {
      leftMotorFinalPower = 0 - totalHeadingCorrection;
      rightMotorFinalPower = totalHeadingCorrection;
    }

    robot.leftFrontMotorLib.move(leftMotorFinalPower);
    robot.leftBackMotorLib.move(leftMotorFinalPower);
    robot.rightFrontMotorLib.move(rightMotorFinalPower);
    robot.rightBackMotorLib.move(rightMotorFinalPower);

    substitutedTime = pros::millis() - enterTime;
    pros::delay(delayTime - substitutedTime);
  }
  displayPosition();
}

void turnDegreesPID_lib(double targetHeadingLib, double turnType, long maxPower,
                        int turnDirection, long timeoutMili,
                        int exitConditionExpectedPasses) {
  turnDegreesPID_lib(targetHeadingLib, turnType, maxPower, turnDirection,
                     ROBOT_TURN_KP, 0, exitConditionExpectedPasses==1?ROBOT_TURN_KD_1:ROBOT_TURN_KD_2, timeoutMili,
                     exitConditionExpectedPasses);
}

void moveToPoint_lib(Point target) {
  goStraightPointPID_lib(target, 127, MOVE_FORWARD, ROBOT_TURN_KP, 0, ROBOT_TURN_KD_1, ROBOT_LINER_KP, 0, ROBOT_LINER_KD, 5000,
                         1);
}
void backToPoint_lib(Point target) {
  goStraightPointPID_lib(target, 127, MOVE_BACKWARD, ROBOT_TURN_KP, 0, ROBOT_TURN_KD_1, ROBOT_LINER_KP, 0, ROBOT_LINER_KD,
                         5000, 1);
}

/*******************************************************************************************
 * This function update the values of x and y coordinates of the robot center
 *******************************************************************************************/
void updatePosition(int updateType, double xPos, double yPos) {
  while (true) {
    if (xyUpdatePermitted == true) {
      xyUpdatePermitted = false; // set this  value to avoid other tasks update
                                 // the following variables
      break;
    }
  }

  if (updateType == POSITION_UPDATE_XY) {
    robotPosition.x = xPos;
    robotPosition.y = yPos;
  } else if (updateType == POSITION_UPDATE_INCREMENT) {
    robotPosition.x = robotPosition.x + xPos;
    robotPosition.y = robotPosition.y + yPos;
  }
  xyUpdatePermitted =
      true; // free permission to allow other tasks update the variables
}

/*******************************************************************************************
 * This function update one of the values for x and y coordinates of the robot
 *center
 *******************************************************************************************/
void updatePosition(int updateType, double pos) {
  while (true) {
    if (xyUpdatePermitted == true) {
      xyUpdatePermitted = false; // set this  value to avoid other tasks update
                                 // the following variables
      break;
    }
  }

  if (updateType == POSITION_UPDATE_X) {
    robotPosition.x = pos;
  } else if (updateType == POSITION_UPDATE_Y) {
    robotPosition.y = pos;
  }
  xyUpdatePermitted =
      true; // free permission to allow other tasks update the variables
}
/*******************************************************************************************
 * This function update to new position p1
 *******************************************************************************************/
void updatePosition(Point newPosition) {
  while (true) {
    if (xyUpdatePermitted == true) {
      xyUpdatePermitted = false; // set this  value to avoid other tasks update
                                 // the following variables
      break;
    }
  }

  robotPosition.x = newPosition.getX();
  robotPosition.y = newPosition.getY();
  xyUpdatePermitted =
      true; // free permission to allow other tasks update the variables
}
double average_heading_radians(double radian1, double radian2) {
  if (std::max(radian1, radian2) > 1.5 * M_PI &&
      std::min(radian1, radian2) < 0.5 * M_PI) {
    return mod_lib((radian1 + radian2 + 2 * M_PI) / 2, 2 * M_PI);
  } else {
    return (radian1 + radian2) / 2;
  }
}
void position_trace_fn(void *param) {

  double pre_X_Encoder = 0;
  double pre_Y_Encoder = 0;
  double cur_X_Encoder = 0;
  double cur_Y_Encoder = 0;
  double pre_Robot_Heading = get_robot_heading_radians_lib();
  double cur_Robot_Heading = 0;

  double moveDistance_X;
  double moveDistance_Y;
  double robot_heading;
  double xx; // x projection
  double yy; // y projection

  while (true) {
    // get Gyro Heading Adjusted according to initial heading;
    cur_Robot_Heading = get_robot_heading_radians_lib();
    robot_heading =
        average_heading_radians(cur_Robot_Heading, pre_Robot_Heading);

    // robot moved vector
    // cur_X_Encoder = robot.x_encoder.get_value();
    cur_Y_Encoder = get_Y_encoder_value_lib();
    // cur_Y_Encoder = (robot.y_left_encoder.get_value() +
    // robot.y_right_encoder.get_value())/2;
    // moveDistance_X = cur_X_Encoder - pre_X_Encoder;
    moveDistance_Y = cur_Y_Encoder - pre_Y_Encoder;
    // pre_X_Encoder = cur_X_Encoder;
    pre_Y_Encoder = cur_Y_Encoder;
    pre_Robot_Heading = cur_Robot_Heading;

    // projection on x, y
    xx = // degreesToDistanceCm(moveDistance_X) * cos(robot_heading - M_PI / 2)
        -degreesToDistanceCm(moveDistance_Y) * sin(robot_heading - M_PI / 2);
    yy = degreesToDistanceCm(moveDistance_Y) * cos(robot_heading - M_PI / 2);
    //+ degreesToDistanceCm(moveDistance_X) * sin(robot_heading - M_PI / 2);

    updatePosition(POSITION_UPDATE_INCREMENT, xx, yy);

    pros::lcd::print(3, "gyro:%.1f", get_robot_heading_lib());
    pros::lcd::print(4, "x:%.1f", robotPosition.x);
    pros::lcd::print(5, "y:%.1f", robotPosition.y);

    pros::delay(5);
  }
}
void testKp(double kp, double offset) {
  robot.inertialSensorLib.tare();
  int count = 1;
  while (true) {
    long enterTime = pros::millis();
    robot.inertialSensorLib.tare();
    turnDegreesPID_lib(get_robot_heading_lib() + 90, ON_SPOT_TURN, 127,
                       COUNTER_CLOCKWISE, kp + count * offset, 0, 0, 5000, 10);

    std::cout << pros::millis() - enterTime << ": " << kp + count * offset
              << std::endl;

    waitForTouch();
    count++;
  }
}
void testKd(double kd, double offset, double power) {
  int count = 0;
  while (true) {
    robot.inertialSensorLib.tare();
    long start = pros::millis();
    turnDegreesPID_lib(get_robot_heading_lib() + 45, ON_SPOT_TURN, power,
                       COUNTER_CLOCKWISE, 7, 0, kd + count * offset, 5000, 2);

    c::delay(500);
    std::cout << pros::millis() - start - 500 << ": " << kd + count * offset
              << "---" << get_robot_heading_lib() << std::endl;

    waitForTouch();
    count++;
  }
}
void testDistanceKd(double kd, double offset, double power) {
  int count = 0;
  while (true) {
    robot.y_left_encoderLib.reset();
    robot.y_right_encoderLib.reset();
    long start = pros::millis();

    goStraightCmPID_lib(60, 90, 90,
                        mod_lib(count, 2) == 0 ? MOVE_FORWARD : MOVE_BACKWARD,
                        ROBOT_TURN_KP, 0, ROBOT_TURN_KD_1, ROBOT_LINER_KP, 0, ROBOT_LINER_KD, 3000, 1);

    c::delay(500);
    std::cout << pros::millis() - start - 500 << ": " << kd + count * offset
              << "---" << get_Y_encoder_value_lib() << std::endl;

    waitForTouch();
    count++;
  }
}
