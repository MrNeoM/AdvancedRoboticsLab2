#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Twist.h>
#include <cstdlib>  // For random numbers
#include <ctime>    // For seeding random numbers
#include <fstream>  // For saving data
#include <sstream>  // For string conversion

// Defines the limit distance threshold
const float SAFE_DISTANCE = 0.5;

// Angle ranges in degrees that we consider "in front" of the robot
const float FRONT_MIN_ANGLE = -10.0;  // -10 degrees (left)
const float FRONT_MAX_ANGLE = 10.0;   // +10 degrees (right)

// Boolean for obstacle detection
bool isCollisionDetected = false;

// Velocity publisher
ros::Publisher velocity_pub;

// To generate a random angle between 0 and 180 degrees and convert it to radians
float getRandomAngle() {
    int random_degrees = rand() % 180;  // Generates a random integer between 0 and 179
    return random_degrees * (M_PI / 180.0);  // Converts to radians
}

// Callback function to process LaserScan data
void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    isCollisionDetected = false;  // Reset collision flag

    // Calculate the index range corresponding to the "front" of the robot
    int front_min_index = (FRONT_MIN_ANGLE - msg->angle_min) / msg->angle_increment;
    int front_max_index = (FRONT_MAX_ANGLE - msg->angle_min) / msg->angle_increment;

    // Loop through only the front-facing data
    for (int i = front_min_index; i <= front_max_index; ++i) {
        float range = msg->ranges[i];

        // If the range is less than the safe distance, mark it as a collision
        if (range < SAFE_DISTANCE && range!=0) {
            isCollisionDetected = true;
            break;
        }
    }
}

// To make the robot move forward
void moveForward() {
    geometry_msgs::Twist move_cmd;
    move_cmd.linear.x = 0.2;  // Move forward at 0.2 m/s
    move_cmd.angular.z = 0.0;
    velocity_pub.publish(move_cmd);
}

// To make the robot rotate in place by a random angle
void rotateRandomly() {
    geometry_msgs::Twist rotate_cmd;
    rotate_cmd.linear.x = 0.0;
    rotate_cmd.angular.z = 1.0;  // Rotates at 1 rad/s

    // Calculates the time to rotate based on the random angle
    float random_angle = getRandomAngle();
    float rotate_duration = random_angle / rotate_cmd.angular.z;  // Time to rotate the random angle

    ros::Rate rate(10);  // 10 Hz loop rate
    ros::Time start_time = ros::Time::now();

    // Rotates for the calculated duration
    while (ros::Time::now() - start_time < ros::Duration(rotate_duration)) {
        velocity_pub.publish(rotate_cmd);
        rate.sleep();
    }
}

// main
int main(int argc, char** argv) {
    // ROS node INIT
    ros::init(argc, argv, "move_avoid_obstacles");
    ros::NodeHandle nh;

    // Seeds random number generator
    srand(time(0));

    // Creates a publisher for /cmd_vel
    velocity_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);

    // Subscribes to the /scan topic
    ros::Subscriber scan_sub = nh.subscribe("/scan", 10, scanCallback);

    // Gets the start time for mapping
    ros::Time start_time = ros::Time::now();

    ros::Rate loop_rate(100);  // 10 Hz

    // Maps for 1 minute
    while (ros::ok()) {
        ros::spinOnce();  // Process incoming messages

        // Rotates if a collision is detected in front
        if (isCollisionDetected) {
            ROS_INFO("Obstacle detected! Rotating to avoid.");
            rotateRandomly();  // Rotates by a random angle
        } else {
            ROS_INFO("Moving forward.");
            moveForward();  // Moves forward if no obstacle is detected
        }

        loop_rate.sleep();
    }

    return 0;
}