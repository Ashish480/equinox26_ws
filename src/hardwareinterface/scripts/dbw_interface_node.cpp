#include "rclcpp/rclcpp.hpp"

#include "can_interface.hpp"
#include "throttle_by_wire.hpp"
#include "brake_by_wire.hpp"
#include "steer_by_wire.hpp"
#include "dashboard.hpp"

class DBWInterfaceNode : public rclcpp::Node
{
public:
    DBWInterfaceNode() : Node("dbw_interface_node")
    {
        can_.initialize("can1");

        control_sub_ = create_subscription<vehiclecontrol::msg::Control>(
            "/vehicle_control",
            10,
            std::bind(&DBWInterfaceNode::controlCallback,
                      this,
                      std::placeholders::_1));

        timer_ = create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&DBWInterfaceNode::readCAN, this));
    }

private:

    CANInterface can_;

    ThrottleByWire throttle_{can_};
    BrakeByWire brake_{can_};
    SteerByWire steer_{can_};
    Dashboard dashboard_{can_};

    void controlCallback(const vehiclecontrol::msg::Control::SharedPtr msg)
    {
        throttle_.sendThrottle(msg->throttle);

        brake_.sendBrake(msg->brake);

        steer_.sendSteering(msg->steering);
    }

    void readCAN()
    {
        struct can_frame frame;

        if(!can_.receiveFrame(frame))
            return;

        brake_.processFeedback(frame);

        steer_.processFeedback(frame);

        dashboard_.processFeedback(frame);
    }

    rclcpp::Subscription<vehiclecontrol::msg::Control>::SharedPtr control_sub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char **argv)
{
    rclcpp::init(argc,argv);

    rclcpp::spin(std::make_shared<DBWInterfaceNode>());

    rclcpp::shutdown();

    return 0;
}
