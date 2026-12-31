#include "vex.h"
#include <vector>
#include <cmath>
#include <cstdio>
#include "gradient-descent.h"

using namespace vex;
using namespace std;

// Added variable declarations so K_drive compiles
float drive_kp = 0, drive_ki = 0, drive_kd = 0;
vector<float> K_drive = {drive_kp, drive_ki, drive_kd}; 
vector<float> h = {0.0001f, 0.0001f, 0.0001f}; 

// Integral squared error (ISE). Cost function is the integral of the squared error.
// Use this when you want to penalize large errors more than small errors.
double JISE(double dt, vector<float> errors){  
    double ise = 0;
    for(int i = 0; i < errors.size(); i++){ 
        ise += pow(errors[i], 2) * dt; // J = ∫ e(t)^2 dt 
    } 
    return ise; 
} 

// Integral absolute error (IAE). Cost function is the integral of the absolute error.
// Use this when you want to penalize all errors equally.
double JIAE(double dt, vector<float> errors){ 
    double iae = 0;
    for(int i = 0; i < errors.size() ; i++){ 
        iae += fabs(errors[i]) * dt; // J = ∫ |e(t)| dt 
    } 
    return iae; 
} 

// Integral time absolute error (ITAE). Cost function is the integral of the time multiplied by the absolute error.
// Use this when you want to penalize errors that occur later in time more than early errors.
double JITAE(double dt, vector<float> errors){
    double itae = 0;
    for(int i = 0; i < errors.size(); i++){ 
        itae += (i * dt) *  fabs(errors[i]) * dt; // J = ∫ t * |e(t)| dt
    } 
    return itae; 
} 

float evaluate_cost(vector<float> K, float target){
    DrivePID(target, K[0], K[1], K[2], 0, 10.0, 200, 2500, 10);
    float forward_cost = JISE(0.01, drive_errors);
    wait(500, msec);
    DrivePID(-target, K[0], K[1], K[2], 0, 10.0, 200, 2500, 10);
    float backward_cost = JISE(0.01, drive_errors);
    float cost = (forward_cost + backward_cost) / 2;
    return cost; 
}


float test_cost(vector<float> K){ 
    return pow(K[0]-2, 2) + pow(K[1]-3, 2) + pow(K[2]-4, 2); 
} 

vector<double> gradient(vector<float> K, vector<float> h, float target){ 
    vector<double> grad; 
    for (int i = 0; i < K.size(); i++){ 
        float K_temp1 = K[i] + h[i]; 
        float K_temp2 = fmax(0.0f, K[i] - h[i]);
        vector<float> K_t = K; 
        K_t[i] = K_temp1; 
        float new_cost1 = evaluate_cost(K_t, target);
        K_t[i] = K_temp2; 
        float new_cost2 = evaluate_cost(K_t, target);
        double derivative = (new_cost1 - new_cost2) / (2 * h[i]);
        grad.push_back(derivative); 
    } 
    return grad; 
} 

vector<float> gradient_descent(vector<float> K, vector<float> h, float eta, int iterations, float target){
    for (int i = 0; i < iterations; i++){ 
        vector<double> grad = gradient(K, h, target);
        for (int j = 0; j < K.size(); j++){ 
            float maxChange[3] = {0.1, 0.05, 0.1};
            float maxGain[3]   = {3, 2, 4};

            float change = eta * grad[j];
            if (change > maxChange[j]) change = maxChange[j];
            if (change < -maxChange[j]) change = -maxChange[j];

            K[j] -= change;
            if (K[j] < 0) K[j] = 0;
            if (K[j] > maxGain[j]) K[j] = maxGain[j];
        }
        printf("grad: %.1f %.1f %.1f | K: %.3f %.3f %.3f\n", grad[0], grad[1], grad[2], K[0], K[1], K[2]);
    } 
    return K; 
}
// void run_test() {
//     vector<float> K_initial = {.2,0,.1}; 
//     h = {0.01f, 0.0001f, 0.02f}; 
//     vector<float> K_optimized = gradient_descent(K_initial, h, drive_errors, 0.1f, 100);

//     for(int i = 0; i < K_optimized.size(); i++){ 
//         printf("K[%d] = %f\n", i, K_optimized[i]); 
//     } 
// }
