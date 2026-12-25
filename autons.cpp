#include "vex.h"

void drive_tuner(float target, float kp, float ki, float kd, int iterations, float eta){

    vector<float> drive_errors;
    
    DrivePID(target, kp, ki, kd, 0, 0.5, 100, 5000, 10);
    printf("Error vector: ");
    for (const auto& error : drive_errors) {
        printf("%.2f ", error);
    }
    printf("\n");
}