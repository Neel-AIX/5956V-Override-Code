#include "vex.h"
 // This file is where we will define our important functions that we will use through all of our code.

 
 // This is used to get rid of controller drift by making the input if less that the given width, set to 0.
 double deadband(double input, double width){
  if (fabs(input)<width){
    return(0);
  }
  return(input);
}


//This changes the motor percentages into voltage values
double to_volt(double percent){
  return(percent*12.0/100.0);
}

// This function converts inches to degrees of rotation for a wheel of a given diameter.
double inchToDegree(double inch, double Diameter){
  double scaleFactor = .75;
  double degree = (inch/(3.14*Diameter))*360*scaleFactor;
  return degree;
}

// Exponential joystick curve
double expoCurve(double x, double expo) {
  // blend between linear (x) and cubic (x^3)
  return expo * (x * x * x) + (1.0 - expo) * x; 
}

// Slew limiter using reference to previous output
double slewFilter(double target, double &last, double rate) {
  double diff = target - last;

  if (fabs(diff) > rate) {
    // move in direction of target by at most "rate"
    last += rate * (diff > 0 ? 1 : -1);
  } else {
    last = target; 
  }
  return last;
}

float to_rad(float angle_deg){
  return(angle_deg/(180.0/M_PI));
}

void flipToggle(int times){
  for(int i=0; i<times; i++){
    toggle.setPosition(0, degrees);
    toggle.spinFor(forward, 216*1.25, degrees, 100, velocityUnits::pct, true);
  }
}

 
int asyncToggleTimes = 1;
int flipToggleTask(){ 
flipToggle(asyncToggleTimes); return 0; 
}
void flipToggleAsync(int times){
  asyncToggleTimes = times;
  vex::task t(flipToggleTask);
}












