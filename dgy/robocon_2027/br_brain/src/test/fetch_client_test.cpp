#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "br_brain/action/fetch.hpp"

using Grab = br_brain::action::Fetch;
using GoalHandleGrab = rclcpp_action::Client<Grab>::GoalHandle;

class GrabClientTest : public rclcpp::Node
{
public:
    GrabClientTest() : Node("grab_client_test")
    {
        // 注册客户端 "grab" 必须和服务器一致
        client_ = rclcpp_action::create_client<Grab>(this, "grab");
    }

    void Send(int item)
    {
        if(!client_->wait_for_action_server(std::chrono::seconds(3)))
        {
            RCLCPP_ERROR(this->get_logger(), "找不到 grab 服务器");
            return;
        }

        Grab::Goal goal;
        goal.item = item;

        rclcpp_action::Client<Grab>::SendGoalOptions opt;

        opt.goal_response_callback =
            [this](const GoalHandleGrab::SharedPtr& gh)
            {
                if(!gh) { RCLCPP_INFO(this->get_logger(), "goal 被拒绝"); return; }
                RCLCPP_INFO(this->get_logger(), "goal 被接受");
                goal_handle_ = gh;
            };

        opt.feedback_callback =
            [this](GoalHandleGrab::SharedPtr,
                   const std::shared_ptr<const Grab::Feedback> fb)
            {
                RCLCPP_INFO(this->get_logger(), "进度 %d", fb->progress);
            };

        opt.result_callback =
            [this](const GoalHandleGrab::WrappedResult& r)
            {
                if(r.result)
                    RCLCPP_INFO(this->get_logger(), "结束 code=%d message=%s",
                                (int)r.code, r.result->message.c_str());
                else
                    RCLCPP_INFO(this->get_logger(), "结束 code=%d 无结果", (int)r.code);
            };

        client_->async_send_goal(goal, opt);   // goal 从这一行发出去
    }

private:
    rclcpp_action::Client<Grab>::SharedPtr client_;
    GoalHandleGrab::SharedPtr goal_handle_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GrabClientTest>();
    node->Send(1);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
