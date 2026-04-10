/**
 * Node responsible for process algorithm
 * receiver loadcell signal feedback (sub_)
 * caculate I ( pid) dependence mode
 * public command to driver node handle
 */
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32.hpp>
#include <msg_interfaces/msg/loadcell_msg.hpp>
#include <msg_interfaces/msg/driver_msg.hpp>

using namespace std::chrono_literals;

class Algorithm : public rclcpp::Node
{
    public:
        Algorithm() : Node("process_algorithm")
        {
            pub_ = this->create_publisher<msg_interfaces::msg::DriverMsg>("/serial/driver",10);
            sub_ = this->create_subscription<msg_interfaces::msg::LoadcellMsg>(
                "/serial/loadcell",10,std::bind(&Algorithm::process_callback,this,std::placeholders::_1)
            );
            this->declare_parameter<double>("setpoint", 0.0);
            setpoint_ = this->get_parameter("setpoint").as_double();
        }
    private:
        rclcpp::Subscription<msg_interfaces::msg::LoadcellMsg>::SharedPtr sub_;  // receive data from loadcell (/serial/loadcell)
        rclcpp::Publisher<msg_interfaces::msg::DriverMsg>::SharedPtr pub_;
        rclcpp::TimerBase::SharedPtr timer_;

        rclcpp::Time last_time_;
        double setpoint_;
        double integral_ = 0.0;
        double prev_error_ = 0.0;
        double kp_ = 1.0;  // Proportional gain
        double ki_ = 0.1;  // Integral gain
        double kd_ = 0.05; // Derivative gain
        bool first_run_ = true;

        void process_callback(const msg_interfaces::msg::LoadcellMsg::SharedPtr msg){
            rclcpp::Time current_time = this->now();

            if (first_run_) {
                last_time_ = current_time;
                first_run_ = false;
                return;
            }

            double dt = (current_time - last_time_).seconds();
            last_time_ = current_time;

            double total_force = msg->value_l_lc + msg->value_r_lc;
             //  Error
            double error = setpoint_ - total_force;

            //  Integral
            integral_ += error * dt;

            //  Anti-windup (giới hạn tích phân)
            double integral_max = 100.0;
            if (integral_ > integral_max) integral_ = integral_max;
            if (integral_ < -integral_max) integral_ = -integral_max;

            // Derivative
            double derivative = (error - prev_error_) / dt;
            prev_error_ = error;

            //  PID output
            double output = kp_ * error + ki_ * integral_ + kd_ * derivative;

            //  Giới hạn output (quan trọng)
            double output_max = 100.0;
            if (output > output_max) output = output_max;
            if (output < -output_max) output = -output_max;
            // out is current set to driver
            msg_interfaces::msg::DriverMsg driver_msg;
            driver_msg.ml_current = output;
            driver_msg.mr_current = output;
            pub_->publish(driver_msg);
        }

};