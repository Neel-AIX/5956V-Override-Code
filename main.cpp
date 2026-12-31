/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       soham                                                     */
/*    Created:      9/28/2026, 4:45:44 PM                                     */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "autons.h"
#include "gradient-descent.h"
#include "PID.h"


using namespace vex;

// A global instance of competition
competition Competition;

// define your global instances of motors and other devices here

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*                                                                           */
/*  You may want to perform some actions before the competition starts.      */
/*  Do them in the following function.  You must return from this function   */
/*  or the autonomous and usercontrol tasks will not be started.  This       */
/*  function is only called once after the V5 has been powered on and        */
/*  not every time that the robot is disabled.                               */
/*---------------------------------------------------------------------------*/

void pre_auton(void) {

//  PneumaticsA.close();

  Inertial20.calibrate();
  while (Inertial20.isCalibrating()) {
    wait(100, msec);
  }



}

/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              Autonomous Task                              */
/*                                                                           */
/*  This task is used to control your robot during the autonomous phase of   */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/


vector<float> H = {1, 1, 1};
void autonomous(void) {
 flipToggleAsync(2);
// DrivePID(inchToDegree(24, 4.0), 0.28f, 0.0f, 2.3f, 0, 10.0, 200, 2500, 10);
// StrafePID(inchToDegree(24, 4.0), 0.28f, 0.0f, 2.3f, 0, 10.0, 200, 2500, 10);
  // drive_tuner(inchToDegree(2, 4.0), 1, 1, 1, 0.1, 0.5, 10, 3, 0.0001, H);
}
 




  



/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              User Control Task                            */
/*                                                                           */
/*  This task is used to control your robot during the user control phase of */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/



void usercontrol(void) {
  // printf("Starting gradient descent...\n");
  // run_gradient_descent_test();
int indexlift=1;
int cooldown=0;
int Ccooldown=0;
const float deadbandWidth=5;  
const float deadbandLiftWidth=15;
const float deadbandTurnWidth=10;  
const float EXPO_FORWARD=.4;   
const float EXPO_STRAFE=0.4;   
const float EXPO_TURN=0.4; 
double lastForward=0;
double lastStrafe=0;
double lastTurn=0;
double slewRate=6;
double distance1=0;
double forwardDirection;
double rotation1;
double strafe;
double lift;
double rawlift;
double frontleft;
double frontright;
double backleft;
double backright;
double maxMagnitude;
double inertialheading;
double  kpTurn=0.05;
double turnCorrection;
bool clawArmed=false; 
bool released=true;
bool slowMode=false;
bool clawtoggle=false; 
  Llift.setPosition(0, degrees);
  Rlift.setPosition(0, degrees);
  while (1) {
  

     forwardDirection=Controller1.Axis3.position();
     rotation1=Controller1.Axis1.position();
     strafe=Controller1.Axis4.position();
     lift=Controller1.Axis2.position();
     rawlift=lift;


       turnCorrection=Inertial20.heading()*kpTurn;

    forwardDirection=deadband(forwardDirection, deadbandWidth);
    rotation1=deadband(rotation1, deadbandTurnWidth);
    strafe=deadband(strafe, deadbandWidth);

    lift=to_volt(deadband(lift, deadbandLiftWidth));
    forwardDirection=to_volt(expoCurve(forwardDirection, EXPO_FORWARD)) ;
    rotation1=to_volt(expoCurve(rotation1, EXPO_TURN)) ;
    strafe=to_volt(expoCurve(strafe, EXPO_STRAFE)) ;

    // forwardDirection=slewFilter(forwardDirection, lastForward, slewRate);
    // rotation1=slewFilter(rotation1, lastTurn, slewRate);
    // strafe=slewFilter(strafe, lastStrafe, slewRate);

     frontleft=forwardDirection+strafe + rotation1;
     frontright=forwardDirection-strafe -rotation1;
     backleft=forwardDirection-strafe +rotation1;
     backright=forwardDirection+strafe-rotation1;

      maxMagnitude=fabs(frontleft);
    if (fabs(frontright) > maxMagnitude) maxMagnitude=fabs(frontright);
    if (fabs(backleft)   > maxMagnitude) maxMagnitude=fabs(backleft);
    if (fabs(backright)  > maxMagnitude) maxMagnitude=fabs(backright);

   if (maxMagnitude > 12.0) {
      frontleft=(frontleft  / maxMagnitude) * 9;
      frontright=(frontright / maxMagnitude) * 9;
      backleft=(backleft   / maxMagnitude) * 9;
      backright=(backright  / maxMagnitude) * 9;
    }

    if(cooldown>0){
      cooldown--;
    } else if (Controller1.ButtonX.pressing()) {
      slowMode=!slowMode;
      cooldown=75;
    }

    if(slowMode){
      FL.spin(forward, frontleft/3, volt);
      FR.spin(forward, frontright/3, volt);
      RL.spin(forward, backleft/3, volt);
      RR.spin(forward, backright/3, volt);
    }
    else {
      FL.spin(forward, frontleft, volt);
      FR.spin(forward, frontright, volt);
      RL.spin(forward, backleft, volt);
      RR.spin(forward, backright, volt);
  }
 




    if (Controller1.ButtonA.pressing()) {
      // if(Controller1.ButtonB.pressing()){
      //   Rlift.spin(forward, 12, volt);
      // }else{
      //   Rlift.spin(reverse, 12, volt);

      // }
    } else if (Controller1.ButtonY.pressing()) {
      // if(Controller1.ButtonB.pressing()){
      //   Llift.spin(forward, 12, volt);
      // }else{
      //   Rlift.spin(reverse, 12, volt);

      // }
    } else if (lift == 0 && indexlift==1) {
      Rlift.stop(hold);
      Llift.stop(hold);
    }else if((Rlift.position(degrees)<-10 || Llift.position(degrees)<-10) && lift<0){
      Rlift.stop(hold);
      Llift.stop(hold);
    } else {
    Lift.spin(forward, lift, volt);
    }




        if(Ccooldown>0){
      Ccooldown--;
    } else if (Controller1.ButtonR1.pressing()) {
      clawtoggle=!clawtoggle;
      Ccooldown=50;
    }
    distance1=DistanceClaw.objectDistance(mm);
    if (released && distance1 > 60) {
      clawArmed=true;
      released=false;
    }
    if (!clawtoggle){
      PneumaticsA.close();
      clawArmed=false;
      released=true;
      indexlift=1;
    } else if (clawtoggle) {
      PneumaticsA.open();
      clawArmed=false;
      released=false;
  // Lift.setVelocity(100, pct);
  // indexlift=2;
  // Lift.spinToPosition (950, degrees,false);  
} else if (distance1 < 45 && clawArmed) {
  //     PneumaticsA.open();
  //     clawArmed=false;
  //     released=false;
  // Lift.setVelocity(100, pct);
  // Lift.spinToPosition (950, degrees,false);
  // indexlift=2;
}


    if (Controller1.ButtonL1.pressing()) {
      toggle.spin(forward, 12, volt);
    } else {
      toggle.stop(coast);
    }

    // Brain.Screen.printAt(50, 70, "Distance Claw: %.2f", distance1);
    // Brain.Screen.printAt(50, 90, "RLift Position: %.2f", Rlift.position(degrees));
    // Brain.Screen.printAt(50, 110, "LLift Position: %.2f", Llift.position(degrees));
    // Brain.Screen.printAt(50, 170, "Inertial Rotation: %.2f", Inertial20.rotation(deg)); 
    // Brain.Screen.printAt(50, 190, "Lift Claw: %.2f", DistanceLift.objectDistance(mm));
 

wait(20, msec);
  }
}










int main() {
  // Set up callbacks for autonomous and driver control periods.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  // Run the pre-autonomous function.
  pre_auton();
  autonomous();

  // Prevent main from exiting with an infinite loop.
  while (true) {
    wait(100, msec);
  }
}
