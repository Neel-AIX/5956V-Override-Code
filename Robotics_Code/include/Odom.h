class Odom{

    float ForwardTracker_center_distance;
    float SidewaysTracker_center_distance;
    float ForwardTracker_position;
    float SideWaysTracker_position;
    float X_position;
    float Y_position;
    float orientation_deg;
    float prev_orientation_deg;
public:
    Odom();
    void set_physical_distances(float ForwardTracker_center_distance, float SidewaysTracker_center_distance);
    void set_position(float X_position, float Y_position, float orientation_deg, float ForwardTracker_position, float SidewaysTracker_position);
    void update_position(float ForwardTracker_position, float SidewaysTracker_position, float orientation_deg);
};