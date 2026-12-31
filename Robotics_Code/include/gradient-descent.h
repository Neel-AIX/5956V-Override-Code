double JISE(double dt, vector<float> errors);
double JIAE(double dt, vector<float> errors);
double JITAE(double dt, vector<float> errors);

float evaluate_cost(vector<float> K, float target);
float test_cost(vector<float> K);
vector<double> gradient(vector<float> K, vector<float> h, vector<float> drive_errors);
vector<float> gradient_descent(vector<float> K, vector<float> h, float eta, int iterations, float target);
