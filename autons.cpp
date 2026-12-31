#include "vex.h"
#include "gradient-descent.h"
#include "PID.h"    

void drive_tuner(float target, float kp, float ki, float kd, float starti,float settle_error, float settle_time, int iterations, float eta, vector<float> h){

    vector<float> K = {kp, ki, kd};
    vector<float> K_new;
    // PID pid(target, kp, ki, kd, 0, 1.5, 100, 5000, 10);
    DrivePID(target, kp, ki, kd, starti, settle_error, settle_time, 5000, 10);

    float dt = 0.01;
    float IAE_initial = JIAE(dt, drive_errors);
    float ISE_initial = JISE(dt, drive_errors);
    float ITAE_initial = JITAE(dt, drive_errors);
    printf("IAE: %.2f | ISE: %.2f | ITAE: %.2f\n", IAE_initial, ISE_initial, ITAE_initial);

    K_new = gradient_descent(K,h, eta, iterations, target);

    DrivePID(target, K_new[0], K_new[1], K_new[2], starti, settle_error, settle_time, 5000, 10);
    float IAE_final = JIAE(dt, drive_errors);
    float ISE_final = JISE(dt, drive_errors);
    float ITAE_final = JITAE(dt, drive_errors);
    printf("IAE: %.2f | ISE: %.2f | ITAE: %.2f\n", IAE_final, ISE_final, ITAE_final);
    printf("K_new: %.2f | %.2f | %.2f\n", K_new[0], K_new[1], K_new[2]);
}
