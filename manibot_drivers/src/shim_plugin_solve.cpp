#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <cstdlib>

using namespace std::chrono_literals;

using std::placeholders::_1;

class ShimSolve : public rclcpp::Node
{

public:

ShimSolve():Node("Shim_plugin_solve")
{
  this->declare_parameter("output_velocity",0.8);

  double angular_output_velocity_ =
   this->get_parameter("output_velocity").as_double();

  velocity_receiver_= this->create_subscription<geometry_msgs::msg::Twist>
("cmd_vel", 10, std::bind(&ShimSolve::cmdVelCallback, this, std::placeholders::_1));

  velocity_publisher_=this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_shim",10);
}


private:

void cmdVelCallback ( const geometry_msgs::msg::Twist::SharedPtr msg)
{
 geometry_msgs::msg::Twist cmdVelNew;

 if ( ( abs(msg->angular.z)>0.18 && abs(msg->angular.z)<0.23 ) && msg->linear.x==0 )
 {
   cmdVelNew.angular.z=1.5*(abs(msg->angular.z))/msg->angular.z;
 }
 else
 {
  cmdVelNew = *msg;
 }

 velocity_publisher_->publish(cmdVelNew);

}

rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;
rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_receiver_;
static constexpr double angular_threshold_=0.2;
double angular_output_velocity_;
};

int main (int argc, char **argv)
{

rclcpp::init(argc,argv);
rclcpp::spin(std::make_shared<ShimSolve>());
rclcpp::shutdown();

return 0;
}
