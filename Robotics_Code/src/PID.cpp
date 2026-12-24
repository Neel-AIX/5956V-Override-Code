#include "vex.h"


/**
 * PID constructor with P, I, D, and starti.
 * Starti keeps the I term at 0 until error is less than starti.
 * 
 * @param error Difference in desired and current position.
 * @param kp Proportional constant.
 * @param ki Integral constant.
 * @param kd Derivative constant.
 * @param starti Maximum error to start integrating.
 */

PID::PID(float error, float kp, float ki, float kd, float starti) :
  error(error),
  kp(kp),
  ki(ki),
  kd(kd),
  starti(starti)
{};

/**
 * PID constructor with settling inputs.
 * The settling system works like this: The robot is settled
 * when error is less than settle_error for a duration of settle_time,
 * or if the function has gone on for longer than timeout. Otherwise
 * it is not settled. Starti keeps the I term at 0 until error is less 
 * than starti.
 * 
 * @param error Difference in desired and current position.
 * @param kp Proportional constant.
 * @param ki Integral constant.
 * @param kd Derivative constant.
 * @param starti Maximum error to start integrating.
 * @param settle_error Maximum error to be considered settled.
 * @param settle_time Minimum time to be considered settled.
 * @param timeout Time after which to give up and move on.
 */

PID::PID(float error, float kp, float ki, float kd, float starti, 
float settle_error, float settle_time, float timeout) :
  error(error),
  kp(kp),
  ki(ki),
  kd(kd),
  starti(starti),
  settle_error(settle_error),
  settle_time(settle_time),
  timeout(timeout)
{};

/**
 * PID constructor with custom update period.
 * The default update period is 10ms, but if you want to run
 * a faster or slower loop, you need to let the settler know.
 * 
 * @param error Difference in desired and current position.
 * @param kp Proportional constant.
 * @param ki Integral constant.
 * @param kd Derivative constant.
 * @param starti Maximum error to start integrating.
 * @param settle_error Maximum error to be considered settled.
 * @param settle_time Minimum time to be considered settled.
 * @param timeout Time after which to give up and move on.
 * @param update_period Loop delay time in ms.
 */

PID::PID(float error, float kp, float ki, float kd, float starti, 
float settle_error, float settle_time, float timeout, float update_period) :
  error(error),
  kp(kp),
  ki(ki),
  kd(kd),
  starti(starti),
  settle_error(settle_error),
  settle_time(settle_time),
  timeout(timeout),
  update_period(update_period)
{};


/**
 * Computes the output power based on the error.
 * Typical PID calculation with some optimizations: When the robot crosses
 * error=0, the i-term gets reset to 0. And, of course, the robot only
 * accumulates i-term when error is less than starti. Read about these at
 * https://georgegillard.com/resources/documents.
 * 
 * @param error Difference in desired and current position.
 * @return Output power.
 */

float PID::compute(float error){
  if (fabs(error) < starti){
    accumulated_error+=error;
  }
  // Checks if the error has crossed 0, and if it has, it eliminates the integral term.
  if ((error>0 && previous_error<0)||(error<0 && previous_error>0)){ 
    accumulated_error = 0; 
  }

  output = kp*error + ki*accumulated_error + kd*(error-previous_error);

  previous_error=error;

  if(fabs(error)<settle_error){
    time_spent_settled+=update_period;
  } else {
    time_spent_settled = 0;
  }

  time_spent_running+=update_period;

  return output;
}

/**
 * Computes whether or not the movement has settled.
 * The robot is considered settled when error is less than settle_error 
 * for a duration of settle_time, or if the function has gone on for 
 * longer than timeout. Otherwise it is not settled.
 * 
 * @return Whether the movement is settled.
 */

bool PID::is_settled(){
  if (time_spent_running>timeout && timeout != 0){
    return(true);
  } // If timeout does equal 0, the move will never actually time out. Setting timeout to 0 is the 
    // equivalent of setting it to infinity.
  if (time_spent_settled>settle_time){
    return(true);
  }
  return(false);
}

vector<float> drive_errors;
double slewRate = 0.5;

void DrivePID(float target, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout, float update_period){
  target=target*sqrt(2);

  PID pid(target, kp, ki, kd, starti, settle_error, settle_time, timeout);

double last_output = 0;

    FL.setPosition(0, deg);
    FR.setPosition(0, deg);
    RL.setPosition(0, deg);
    RR.setPosition(0, deg);
    drive_errors.clear(); 
    double targetheading=Inertial20.heading();
  while(!pid.is_settled()){

    float current = (FL.position(deg) + FR.position(deg) + RL.position(deg) + RR.position(deg))/4;
    float error = target - current;
    drive_errors.push_back(error);
    float output = pid.compute(error);
    double errorheading=targetheading-Inertial20.heading();
    errorheading*= (kp+kd);
if (output > 75.0) output = 75.0;
if (output < -75.0) output = -75.0; 
FL.spin(forward, to_volt(slewFilter(output, last_output, slewRate)), volt);
RL.spin(forward, to_volt(slewFilter(output, last_output, slewRate)), volt);
FR.spin(forward, to_volt(slewFilter(output, last_output, slewRate)), volt);
RR.spin(forward, to_volt(slewFilter(output, last_output, slewRate)), volt);

    wait(update_period, msec);
  }
printf("FL: %.0f | FR: %.0f | RL: %.0f | RR: %.0f\n",
       FL.position(deg), FR.position(deg), RL.position(deg), RR.position(deg));

FL.stop(hold);
FR.stop(hold);
RL.stop(hold);
RR.stop(hold);


}


vector<float> strafe_errors;
void StrafePID(float target, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout, float update_period){

    target=target*sqrt(2);
  PID pid(target, kp, ki, kd, starti, settle_error, settle_time, timeout);

 double last_output = 0;
    FL.setPosition(0, deg);
    FR.setPosition(0, deg);
    RL.setPosition(0, deg);
    RR.setPosition(0, deg);
    strafe_errors.clear();

  while(!pid.is_settled()){

    float current = (FL.position(deg) - FR.position(deg) - RL.position(deg) + RR.position(deg))/4;
    strafe_errors.push_back(current);
    float error = target - current;
    float output = pid.compute(error);


if (output > 75.0) output = 75.0;
if (output < -75.0) output = -75.0; 
    FL.spin(forward, to_volt(slewFilter(output, last_output, slewRate)), volt);
    FR.spin(forward, -to_volt(slewFilter(output, last_output, slewRate)), volt);
    RL.spin(forward, -to_volt(slewFilter(output, last_output, slewRate)), volt);
    RR.spin(forward, to_volt(slewFilter(output, last_output, slewRate)), volt);
    wait(update_period, msec);
  }
FL.stop(brake);
FR.stop(brake);
RL.stop(brake);
RR.stop(brake);
}

vector<float> turn_errors;
void TurnPID(float target, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout, float update_period){

  PID pid(target, kp, ki, kd, starti, settle_error, settle_time, timeout);

    FL.setPosition(0, deg);
    FR.setPosition(0, deg);
    RL.setPosition(0, deg);
    RR.setPosition(0, deg);
    Inertial20.setRotation(0, deg);
    turn_errors.clear();
 double last_output = 0;
  while(!pid.is_settled()){

    float current = (Inertial20.rotation(deg));
    turn_errors.push_back(current);
    float error = target - current;
    float output = pid.compute(error);

    if (output > 75.0) output = 75.0;
    if (output < -75.0) output = -75.0;
    FL.spin(forward, to_volt(slewFilter(output, last_output, slewRate)), volt);
    FR.spin(forward, -to_volt(slewFilter(output, last_output, slewRate)), volt);
    RL.spin(forward, to_volt(slewFilter(output, last_output, slewRate)), volt);
    RR.spin(forward, -to_volt(slewFilter(output, last_output, slewRate)), volt);
    wait(update_period, msec);
  }
  FL.stop(brake);
  FR.stop(brake);
  RL.stop(brake);
  RR.stop(brake);
}











// void FusionPID(float Ftarget, float Starget, float Ttarget, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout, float update_period){
//       Ftarget=Ftarget*sqrt(2);
//       Starget=Starget*sqrt(2);
// PID StraightPID(Ftarget, kp, ki, kd, starti, settle_error, settle_time, timeout);
// PID StrafePID(Starget, kp, ki, kd, starti, settle_error, settle_time, timeout);
// PID TurnPID(Ttarget, kp, ki, kd, starti, settle_error, settle_time, timeout);



//     FL.setPosition(0, deg);
//     FR.setPosition(0, deg);
//     RL.setPosition(0, deg);
//     RR.setPosition(0, deg);
//     Inertial20.setRotation(0, deg);

// double prevForward = 0;
// double prevStrafe = 0;
// double fieldY = 0;
// double fieldX = 0;

//   while(!(StraightPID.is_settled() && StrafePID.is_settled() && TurnPID.is_settled())){

//   double rawForward=(FL.position(deg) + FR.position(deg) + RL.position(deg) + RR.position(deg))/4;
//   double rawStrafe=(FL.position(deg) - FR.position(deg) - RL.position(deg) + RR.position(deg))/4;
//   double turnDrive=Inertial20.rotation(deg);  

//   double dForward = rawForward - prevForward;
//   double dStrafe  = rawStrafe - prevStrafe;
//   prevForward = rawForward;
//   prevStrafe  = rawStrafe;
//   double rad = turnDrive * (M_PI / 180.0);
//   fieldY += dForward * cos(rad) - dStrafe * sin(rad);
//   fieldX += dForward * sin(rad) + dStrafe * cos(rad);
    
//   double Ferror = Ftarget - fieldY;
//   double Foutput = StraightPID.compute(Ferror);
//   double Serror = Starget - fieldX;
//   double Soutput = StrafePID.compute(Serror);
//   double Terror = Ttarget - turnDrive;
//   double Toutput = TurnPID.compute(Terror);


//  double RobotY = Foutput * cos(turnDrive*M_PI/180) + Soutput * sin(turnDrive*M_PI/180);
//  double RobotX = -Foutput * sin(turnDrive*M_PI/180) + Soutput * cos(turnDrive*M_PI/180);  

//     double frontleft  = RobotY + RobotX + Toutput;
//     double frontright = RobotY - RobotX - Toutput;
//     double backleft   = RobotY - RobotX + Toutput;
//     double backright  = RobotY + RobotX - Toutput;

 

// double maxMagnitude = fabs(frontleft);
// if (fabs(frontright) > maxMagnitude) {
//   maxMagnitude = fabs(frontright);
// }
// if (fabs(backleft) > maxMagnitude) {
//   maxMagnitude = fabs(backleft);
// }
// if (fabs(backright) > maxMagnitude) {
//   maxMagnitude = fabs(backright);
// }
// if (maxMagnitude > 100) {
//   frontleft  = (frontleft  / maxMagnitude) * 100.0;
//   frontright = (frontright / maxMagnitude) * 100.0;
//   backleft   = (backleft   / maxMagnitude) * 100.0;
//   backright  = (backright  / maxMagnitude) * 100.0;
// }

//     FL.spin(forward, to_volt(frontleft), volt);
//     FR.spin(forward, to_volt(frontright), volt);
//     RL.spin(forward, to_volt(backleft), volt);
//     RR.spin(forward, to_volt(backright), volt);
//     // printf("FL_V: %.2f | Ferr: %.1f | Serr: %.1f | Terr: %.1f\n", 
//        to_volt(frontleft), Ferror, Serror, Terror);

//     wait(update_period, msec);
//   }
//   FL.stop(brake);
//   FR.stop(brake);
//   RL.stop(brake);
//   RR.stop(brake);
// }








