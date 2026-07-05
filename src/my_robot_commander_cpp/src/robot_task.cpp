#include <rclcpp/rclcpp.hpp>
#include <example_interfaces/msg/bool.hpp>
#include <example_interfaces/msg/string.hpp>
#include <my_robot_interfaces/msg/pose_command.hpp>

using Bool = example_interfaces::msg::Bool;
using PoseCmd = my_robot_interfaces::msg::PoseCommand;
using String = example_interfaces::msg::String;

class RobotTask : public rclcpp::Node
{
public:
    RobotTask() : Node("robot_task")
    {
        pose_pub_ = create_publisher<PoseCmd>("pose_command", 10);
        gripper_pub_ = create_publisher<Bool>("open_gripper", 10);
        named_target_pub_ = create_publisher<String>("named_target_command", 10);

        timer_ = create_wall_timer(
            std::chrono::seconds(2),
            std::bind(&RobotTask::runTask, this));
    }

private:
    void sendPose(double x, double y, double z,
                  double roll, double pitch, double yaw,
                  bool cartesian = false)
    {
        PoseCmd msg;
        msg.x = x;
        msg.y = y;
        msg.z = z;
        msg.roll = roll;
        msg.pitch = pitch;
        msg.yaw = yaw;
        msg.cartesian_path = cartesian;
        pose_pub_->publish(msg);
    }

    void sendGripper(bool open)
    {
        Bool msg;
        msg.data = open;
        gripper_pub_->publish(msg);
    }

    void sendNamedTarget(const std::string &name)
    {
        String msg;
        msg.data = name;
        named_target_pub_->publish(msg);
    }

    void runTask()
    {
        timer_->cancel();

        // 1. Open gripper
        sendGripper(true);
        std::this_thread::sleep_for(std::chrono::seconds(3));

        // 2. Move to pick location (above object)
        sendPose(0.7, 0.0, 0.4, 3.14, 0.0, 0.0);
        std::this_thread::sleep_for(std::chrono::seconds(5));

        // 3. Go down to object (Cartesian)
        sendPose(0.7, 0.0, 0.2, 3.14, 0.0, 0.0, true);
        std::this_thread::sleep_for(std::chrono::seconds(4));

        // 4. Close gripper (pick)
        sendGripper(false);
        std::this_thread::sleep_for(std::chrono::seconds(3));

        // 5. Go back up (Cartesian)
        sendPose(0.7, 0.0, 0.4, 3.14, 0.0, 0.0, true);
        std::this_thread::sleep_for(std::chrono::seconds(4));

        // 6. Move to place location (above drop point)
        sendPose(0.0, 0.7, 0.4, 3.14, 0.0, 0.0);
        std::this_thread::sleep_for(std::chrono::seconds(5));

        // 7. Go down to place (Cartesian)
        sendPose(0.0, 0.7, 0.2, 3.14, 0.0, 0.0, true);
        std::this_thread::sleep_for(std::chrono::seconds(4));

        // 8. Open gripper (place)
        sendGripper(true);
        std::this_thread::sleep_for(std::chrono::seconds(3));

        // 9. Go back up (Cartesian)
        sendPose(0.0, 0.7, 0.4, 3.14, 0.0, 0.0, true);
        std::this_thread::sleep_for(std::chrono::seconds(4));

        // 10. Go to home position using named target
        sendNamedTarget("home");
        std::this_thread::sleep_for(std::chrono::seconds(5));
    }

    rclcpp::Publisher<PoseCmd>::SharedPtr pose_pub_;
    rclcpp::Publisher<Bool>::SharedPtr gripper_pub_;
    rclcpp::Publisher<String>::SharedPtr named_target_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotTask>());
    rclcpp::shutdown();
    return 0;
}