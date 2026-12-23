#include <sstream>
#include <string>
#include <cmath>
#include <vector>
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"

// TODO: Include any additional headers needed for your implementation.

using namespace std;

class PurePursuit : public rclcpp::Node
{
private:
    // TODO: Define any variables and ROS2 parameters needed for your implementation.
    //       For example: waypoints, current waypoint index, wheelbase, etc.

public:
    PurePursuit() : Node("pure_pursuit_node")
    {
        // launch/levine_launch.py sets track:=levine,
        // launch/spielberg_launch.py sets track:=spielberg
        std::string track = this->declare_parameter<std::string>("track", "levine");

        // TODO: Load the waypoints for the selected track from your package's waypoints/ directory.
        //       You may use ament_index_cpp::get_package_share_directory() to locate the package directory.

        // TODO: Create a subscriber to the vehicle's odometry (/ego_racecar/odom) for localization.

        // TODO: Create a publisher for the Ackermann drive command (/drive).
    }

    void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
    {
        // TODO: Extract the vehicle's current position and orientation.

        // TODO: Find the waypoint to track based on the vehicle's
        //       current position and the desired lookahead distance.

        // TODO: Transform the goal waypoint from the world frame to the vehicle frame.

        // TODO: Calculate the curvature and corresponding steering angle using the Pure Pursuit algorithm.

        // TODO: Set the vehicle's speed and steering angle.

        // TODO: Publish the drive command. Remember to limit the steering angle.
    }

    ~PurePursuit() {}
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PurePursuit>());
    rclcpp::shutdown();
    return 0;
}
