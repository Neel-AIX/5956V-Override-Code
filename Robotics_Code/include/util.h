#include "vex.h"


double deadband(double input, double width);
double to_volt(double percent);
double inchToDegree(double inch, double Diameter);
double expoCurve(double x, double expo);
double slewFilter(double target, double &last, double rate);
float to_rad(float angle_deg);
void flipToggle(int times);
int flipToggleTask();
void flipToggleAsync(int times);