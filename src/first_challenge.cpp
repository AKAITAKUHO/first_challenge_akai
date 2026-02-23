#include "first_challenge/first_challenge.hpp"
#include <math.h>

FirstChallenge::FirstChallenge() : Node("first_challenge")
{   
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom",
        rclcpp::QoS(1),
        std::bind(&FirstChallenge::odometry_callback, this, std::placeholders::_1)
    );
    
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel",
        rclcpp::QoS(1)
    );
}

void FirstChallenge::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    odom_ = *msg;
}

bool FirstChallenge::can_move()
{
    return odom_.has_value();
}

bool FirstChallenge::is_goal()
{
    if (calc_distance() >= goal_dist_){
        return true;
    }
    return false;
}

double FirstChallenge::calc_distance()
{
    double x = odom_.value().pose.pose.position.x;
    double y = odom_.value().pose.pose.position.y;
    return sqrt(x * x + y * y);
}

void FirstChallenge::run(float velocity, float omega)
{
    cmd_vel_.linear.x = velocity;
    cmd_vel_.angular.z = omega;
    cmd_vel_pub_->publish(cmd_vel_);
}

void FirstChallenge::set_cmd_vel()
{
    if (is_goal()){
        run(0.0, 0.0);
    } else {
        run(velocity_, 0.0);
    }
}