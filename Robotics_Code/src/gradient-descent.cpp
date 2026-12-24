#include <vector>
#include <cmath>
#include <cstdio>
#include "vex.h"
#include "stdio.h"

using namespace vex;
using namespace std;

// Added variable declarations so K_drive compiles
float drive_kp = 0, drive_ki = 0, drive_kd = 0;
float strafe_kp = 0, strafe_ki = 0, strafe_kd = 0;
float turn_kp = 0, turn_ki = 0, turn_kd = 0;

vector<float> K_drive = {drive_kp, drive_ki, drive_kd}; 
vector<float> K_strafe = {strafe_kp, strafe_ki, strafe_kd};
vector<float> K_turn = {turn_kp, turn_ki, turn_kd};
vector<float> h = {0.0001f, 0.0001f, 0.0001f}; 
double ise = 0; 
double iae = 0; 
double itae = 0; 

// Integral squared error (ISE). Cost function is the integral of the squared error.
// Use if you want to penalize large errors more than small errors.
double JISE(double dt, vector<float> errors){ 
    for(int i = 0; i < errors.size(); i++){ 
        ise += pow(errors[i], 2) * dt; // J = ∫ e(t)^2 dt 
    } 
    return ise; 
} 

// Integral absolute error (IAE). Cost function is the integral of the absolute error.
// Use this if you want to penalize all errors equally, regardless of size.
double JIAE(double dt, vector<float> errors){ 
    for(int i = 0; i < errors.size() ; i++){ 
        iae += fabs(errors[i]) * dt; // J = ∫ |e(t)| dt 
    } 
    return iae; 
} 

// Integral time absolute error (ITAE). Cost function is the integral of the time multiplied by the absolute error.
// Use this if you want to penalize errors that occur later in the process more than errors that occur earlier
double JITAE(double dt, vector<float> errors){ 
    for(int i = 0; i < errors.size(); i++){ 
        itae += i * fabs(errors[i]) * dt * dt; // J = ∫ t * |e(t)| dt 
    } 
    return itae; 
} 

// Evaluate the cost for a given set of PID constants K. This function runs the DrivePID function with the given constants and calculates the cost using the JISE function.
float evaluate_cost(vector<float> K, void (*PID)(float, float, float, float, float, float, float, float, float), float dt, vector<float> drive_errors){ 
    ise = 0; 
    PID(10, K[0], K[1], K[2], 0, 10.0, 200, 2500, 10);
    float cost = JISE(dt, drive_errors); 
    return cost; 
}


float test_cost(vector<float> K){ 
    return pow(K[0]-2, 2) + pow(K[1]-3, 2) + pow(K[2]-4, 2); 
} 

vector<double> gradient(vector<float> K, vector<float> h){ 
    vector<double> grad; 
    float baseline_cost = test_cost(K); 
    for (int i = 0; i < K.size(); i++){ 
        float K_temp = K[i] + h[i]; 
        vector<float> K_t = K; 
        K_t[i] = K_temp; 
        float new_cost = test_cost(K_t); 
        double derivative = (new_cost - baseline_cost) / h[i]; 
        grad.push_back(derivative); 
    } 
    return grad; 
} 

vector<float> gradient_descent(vector<float> K, vector<float> h, float eta, int iterations){ 
    for (int i = 0; i < iterations; i++){ 
        vector<double> grad = gradient(K, h); 
        for (int j = 0; j < K.size(); j++){ 
            K[j] -= eta * grad[j]; 
        } 
    } 
    return K; 
} 

void run_test() {
    vector<float> K_initial = {.2,0,.1}; 
    h = {0.01f, 0.0001f, 0.02f}; 
    vector<float> K_optimized = gradient_descent(K_initial, h, 0.1f, 100); 

    for(int i = 0; i < K_optimized.size(); i++){ 
        printf("K[%d] = %f\n", i, K_optimized[i]); 
    } 
}