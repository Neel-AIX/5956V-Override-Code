#pragma once
#include "vex.h"
#include <vector>

extern std::vector<float> drive_errors;

class PID {
public:
float error;
float kp=0;
float ki=0;
float kd=0; 
float starti;
float settle_error;
float settle_time;
float timeout;
float update_period=10;
float accumulated_error=0;
float previous_error=error;
float output=0;
float time_spent_settled=0;
float time_spent_running=0;


PID(float error, float kp, float ki, float kd, float starti);

PID(float error, float kp, float ki, float kd, float starti, 
float settle_error, float settle_time, float timeout);

PID(float error, float kp, float ki, float kd, float starti, 
float settle_error, float settle_time, float timeout, float update_period);

 float compute(float error);

 bool is_settled();
};

bool PID::is_settled();
void  run_gradient_descent_test();
void DrivePID(float target, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout, float update_period);
void StrafePID(float target, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout, float update_period); 
void TurnPID(float target, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout, float update_period);
void FusionPID(float Ftarget, float Starget, float Ttarget, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout, float update_period);
