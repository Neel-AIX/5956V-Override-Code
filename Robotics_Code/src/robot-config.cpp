#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;

controller Controller1(vex::controllerType::primary);


motor RR = motor(PORT17, ratio18_1, true);
motor RL = motor(PORT16, ratio18_1, false); 
motor FL = motor(PORT2, ratio18_1, false);
motor FR = motor(PORT10, ratio18_1, true);
motor Llift =motor(PORT11, ratio36_1, false);
motor Rlift=motor(PORT3, ratio36_1, true);
motor toggle = motor(PORT5, ratio36_1, false);
motor_group Lift = motor_group(Llift, Rlift);
motor_group Base = motor_group(RR,RL,FL,FR);
distance DistanceClaw = distance(PORT6);
distance DistanceLift = distance(PORT19);
inertial Inertial20 = inertial(PORT20);
pneumatics PneumaticsA=pneumatics(Brain.ThreeWirePort.A);