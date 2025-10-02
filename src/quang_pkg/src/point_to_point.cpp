#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/input_rc.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/distance_sensor.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <eigen3/Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <stdint.h>

#include <chrono>
#include <iostream>
#include <fstream>
#include <cmath>

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace px4_msgs::msg;

#define M_PI 3.14159265358979323846
#define M_PI_2 1.57079632679489661923
#define M_PI_4 0.78539816339744830962
#define M_PI_6 0.52359877559829887308
#define M_PI_8 0.39269908169
#define M_PI_10 0.3141592653589793238
#define M_PI_15 0.20943951023931953
#define M_PI_25 0.12566370614359174

#define MANUAL_MODE 0
#define OFFBOARD_MODE 14
#define POSITION_MODE 2

constexpr unsigned int READY = 0;
constexpr unsigned int MANUAL = 1;
constexpr unsigned int ARM = 2;
constexpr unsigned int TAKEOFF = 3;
constexpr unsigned int LANDING = 4;
constexpr unsigned int OFFBOARD = 6;
constexpr unsigned int POSITION = 7;
constexpr unsigned int STOP = 100;
unsigned int STEP = READY;
bool armed_;
unsigned int nav_state_ = 99;

float x = 0.0, y = 0.0, z = 0.0;
float vx = 0.0, vy = 0.0, vz = 0.0;
float x_body = 0.0, y_body = 0.0;
float vx_body = 0.0, vy_body = 0.0;

float x_des = 0.0, y_des = 0.0, z_des = 0.0;
float vx_des = 0.0, vy_des = 0.0, vz_des = 0.0;
float x_des_body = 0.0, y_des_body = 0.0;
float vx_des_body = 0.0, vy_des_body = 0.0;

float roll = 0.0, pitch = 0.0, yaw = 0.0;
float roll_des = 0.0, pitch_des = 0.0, yaw_des = 0.0;
float quaternion[4];  

int px, py, shape_id;
float x_circle = 0.0, y_circle = 0.0;
float x_pre = 0.0, y_pre = 0.0, x_filtered = 0.0, y_filtered = 0.0, alpha = 0.5;
int rc_offboard_sw6 = 0;

unsigned int offboard_setpoint_counter_;
// PID
float integral1_x = 0.0, integral1_y = 0.0, integral1_z = 0.0;
float integral2_x = 0.0, integral2_y = 0.0, integral2_z = 0.0;

float dt = 0.02;

float x_target[7] = {0.0,   11.0,   15.0,   15.0,   15.0,   19.5,   0.0};
float y_target[7] = {0.0,   0.0,    0.0,    -3.0,    3.0,    0.0,   0.0};
int target_index = 0;
// system params
float g = 9.8;
float m = 1.545;
float b = 4.6 * pow(10,-6);
float omg_max = 1100;
float f_max = 4 * b * pow(omg_max,2); 
float thrust_z = 0.5, fz = 0.0;  
float max_thrust = -0.3;

// Class definition
class OffboardControl : public rclcpp::Node
{
public:
    OffboardControl() : Node("offboard_control")
    {
      rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
      auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 10), qos_profile);

        offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
        vehicle_attitude_setpoint_publisher_ = this->create_publisher<VehicleAttitudeSetpoint>("/fmu/in/vehicle_attitude_setpoint", 10);
        vehicle_command_publisher_ = this->create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);

        vehicle_attitude_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleAttitude>(
          "/fmu/out/vehicle_attitude", qos,
          [this](const px4_msgs::msg::VehicleAttitude::UniquePtr msg) {
      
            double w = msg->q[0];
            double x = msg->q[1];
            double y = msg->q[2];
            double z = msg->q[3];

            roll = atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)) ;
            pitch = asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
            yaw = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)) ;
          });

        vehicle_local_position_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
          "/fmu/out/vehicle_local_position", qos,
          [this](const px4_msgs::msg::VehicleLocalPosition::UniquePtr msg) {
            x = msg->x; y = msg->y; 
            x_body = x*cos(yaw_des) + y*sin(yaw_des);
            y_body = -x*sin(yaw_des) + y*cos(yaw_des);
            z = msg->z;
            vx = msg->vx; vy = msg->vy; vz = msg->vz;
            vx_body = vx*cos(yaw_des) + vy*sin(yaw_des);
            vy_body = -vx*sin(yaw_des) + vy*cos(yaw_des);
          });

        vehicle_status_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status", qos, 	[this](const px4_msgs::msg::VehicleStatus::UniquePtr msg) {
            armed_ = msg->arming_state ==2;  // ARMED = 2
            nav_state_ = msg->nav_state;
        });

        input_rc_subscriber_ = this->create_subscription<px4_msgs::msg::InputRc>(
          "/fmu/out/input_rc", qos,
          [this](const px4_msgs::msg::InputRc::UniquePtr msg) {
            rc_offboard_sw6 = msg->values[5];
          });

        timer_ = this->create_wall_timer(20ms, std::bind(&OffboardControl::timer_callback, this));
        offboard_setpoint_counter_ = 0;
    }

    // Timer callback function
    void timer_callback()
    {
        publish_offboard_control_mode();
        RCLCPP_INFO(this->get_logger(), "z = %.3f, x_body = %.3f, y_body = %.3f", z, x_body, y_body);
        if(rc_offboard_sw6 > 1500)
			{
				offboard_setpoint_counter_++;
				switch (STEP)
				{
					case READY:
                        if(nav_state_ != MANUAL_MODE)	
                            this->manual();
                        else
                        {
                            STEP = MANUAL;
                            RCLCPP_INFO(this->get_logger(), "Manual Mode");
                            offboard_setpoint_counter_ = 0;
                        }
                    break;        

                    case MANUAL:
                        if(!armed_)
                        {
                            this->arm();
                            offboard_setpoint_counter_ = 0;
                        }
                        else
                        {
                            RCLCPP_INFO(this->get_logger(), "vehicle armed");
                            if(offboard_setpoint_counter_ > 25)
                            {
                                STEP = ARM;
                            }
                        }
					break;

                    case ARM:
                        if(nav_state_ != POSITION_MODE)
                        {
                            this->position();
                        }
                        else
                        {
                            STEP = POSITION;
                            RCLCPP_INFO(this->get_logger(), "Position Mode");
                        }
                    break;

                    case POSITION:
                        if(nav_state_ != OFFBOARD_MODE)	
                            this->offboard();
                        else
                        {
                            STEP = OFFBOARD;
                            RCLCPP_INFO(this->get_logger(), "Offboard Mode");
                            offboard_setpoint_counter_ = 0;
                            z_des = -2.0;
                            yaw_des = yaw;
                            x_des_body = x_target[target_index];
                            y_des_body = y_target[target_index];
                        }
                    break;

                    case OFFBOARD:
                       RCLCPP_INFO(this->get_logger(), "z_des = %.3f, x_des = %.3f, y_des = %.3f", z_des, x_des_body, y_des_body);
                       
                        switch(target_index)
                        {
                            case 0: //takeoff
                                this->controller(x_des_body, y_des_body, z_des);
                                if(offboard_setpoint_counter_ > 250) // delay 50x20ms = 1s 
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index = target_index + 1;
                                    x_des_body = x_target[target_index];
                                    y_des_body = y_target[target_index];
                                }
                            break;
                            case 1: 
                            this->controller(x_des_body, y_des_body, z_des);
                                if(offboard_setpoint_counter_ > 600) // delay 50x20ms = 1s 
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index = target_index + 1;
                                    x_des_body = x_target[target_index];
                                    y_des_body = y_target[target_index];
                                }
                            break;
                            case 2:
                            this->controller(x_des_body, y_des_body, z_des);
                                if(offboard_setpoint_counter_ > 300) // delay 50x20ms = 1s 
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index = target_index + 1;
                                    x_des_body = x_target[target_index];
                                    y_des_body = y_target[target_index];
                                }
                            break;
                            case 3:
                            this->controller(x_des_body, y_des_body, z_des);
                                if(offboard_setpoint_counter_ > 250) // delay 50x20ms = 1s 
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index = target_index + 1;
                                    x_des_body = x_target[target_index];
                                    y_des_body = y_target[target_index];
                                }
                            break;
                            case 4:
                            this->controller(x_des_body, y_des_body, z_des);
                                if(offboard_setpoint_counter_ > 400) // delay 50x20ms = 1s 
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index = target_index + 1;
                                    x_des_body = x_target[target_index];
                                    y_des_body = y_target[target_index];
                                }
                            break;
                            case 5:
                            this->controller(x_des_body, y_des_body, z_des);
                                if(offboard_setpoint_counter_ > 300) // delay 50x20ms = 1s 
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index = target_index + 1;
                                    x_des_body = x_target[target_index];
                                    y_des_body = y_target[target_index];
                                }
                            break;
                            case 6:
                                this->controller(x_des_body, y_des_body, z_des);
                                if(offboard_setpoint_counter_ > 750) // delay 50x20ms = 1s 
                                {
                                    offboard_setpoint_counter_ = 0;
                                    // target_index = target_index + 1;
                                    // x_des_body = x_target[target_index];
                                    // y_des_body = y_target[target_index];
                                    STEP = LANDING;
                                }
                            break;
                        }
                    break;
                    case LANDING:
                        {
                            z_des = 1.0;
                            x_des_body = 0.0;
                            y_des_body = 0.0;
                            RCLCPP_INFO(this->get_logger(), "z_des = %.3f, x_des = %.3f, y_des = %.3f", z_des, x_des_body, y_des_body);
                            std::thread control_thread([this] {
                                if (z > -0.5)
                                {
                                    max_thrust = 0.0;
                                }
                                else
                                {
                                    max_thrust = -0.4;
                                }
                                Controller_z(z_des, max_thrust);
                                Controller_xy(x_des_body, y_des_body);
                                publish_vehicle_attitude_setpoint();
                            });
                            control_thread.detach();  // Detach the thread so it runs asynchronously
                        }
                    break;
                    // case STOP:
                    //     {
                    //         this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0);
                    //         RCLCPP_INFO(this->get_logger(), "Disarm command sent");
                    //         STEP = READY;
                    //     }
                    // break;
                }
            }
        else	this->position();
    }
    void controller(float x_des_, float y_des_, float z_des_)
    {
        // Execute controller logic in a separate thread
        std::thread control_thread([this, x_des_, y_des_, z_des_] {
            Controller_z(z_des_);
            Controller_xy(x_des_, y_des_);
            publish_vehicle_attitude_setpoint();
        });
        control_thread.detach();  // Detach the thread so it runs asynchronously
    }
    // Publish functions
    void publish_vehicle_attitude_setpoint()
    {
        VehicleAttitudeSetpoint msg{};
        msg.thrust_body[0] = 0.0;
        msg.thrust_body[1] = 0.0;
        msg.thrust_body[2] = thrust_z;
        msg.q_d[0] = quaternion[0];
        msg.q_d[1] = quaternion[1];
        msg.q_d[2] = quaternion[2];
        msg.q_d[3] = quaternion[3];
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        vehicle_attitude_setpoint_publisher_->publish(msg);
    }

    float PID_inner(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral)
    {
        float err = DesiredValue - CurrentValue;
        float PID = Kp * err + ki * integral;
        integral += err * dt;
        integral = std::clamp(integral, -1.0f, 1.0f);
        return PID;
    }
    
    float PID_outter(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral)
    {
        float err = DesiredValue - CurrentValue;
        float PID = Kp * err + ki * integral;
        integral += err * dt;
        integral = std::clamp(integral, -1.0f, 1.0f);
        return std::clamp(PID, -2.0f, 2.0f);
    }
    void Controller_z(float DesiredValue, float max_thrust_ = -0.3, float min_thrust_ = -0.7)
    {
      float wn = 3.0;
      float shi = 0.8;
      float kp1 = 2*wn*shi;
      float kp2 = wn/(2*shi);
      float ki = 0.0f;
    
      float PID_out = PID_outter(DesiredValue, z, kp2, ki, integral2_z);
      PID_out = std::clamp(PID_out, -1.0f, 1.0f);
      float PID = PID_inner(PID_out, vz, kp1, ki, integral1_z);
    
      fz = ((g - PID) * m) / (cos(roll) * cos(pitch));
      float thrust = -fz/f_max;
      thrust_z = std::clamp(thrust, min_thrust_, max_thrust_);
    }

    void Controller_xy(float x_filtered_, float y_filtered_)
    {
      float wn = 1.1;
      float shi = 0.85;
      float kp1 = 2*wn*shi;
      float kp2 = wn/(2*shi);
      float ki1 = 0.0;
      float ki2 = 0.0;
    //   float x_des_body_ = 0.0;
    //   float y_des_body_ = 0.0;
    
      float ux1 = PID_inner(PID_outter(x_filtered_, x_body, kp2, ki2, integral2_x), vx_body, kp1, ki1, integral1_x);
      float uy1 = PID_inner(PID_outter(y_filtered_, y_body, kp2, ki2, integral2_y), vy_body, kp1, ki1, integral1_y);
  
      float ux = -(ux1 * m) / fz;
      float uy = -(uy1 * m) / fz;
    
      // float Roll_d = asin(std::clamp(ux * sin(yaw_des) - uy * cos(yaw_des), -1.0, 1.0));
      // float Pitch_d = asin(std::clamp((ux * cos(yaw_des) + uy * sin(yaw_des)) / cos(Roll_d), -1.0, 1.0));
    
      float Roll_d = asin(std::clamp(-uy, -1.0f, 1.0f));
      float Pitch_d = asin(std::clamp(ux, -1.0f, 1.0f));
    
      Roll_d = std::clamp(Roll_d, (float)(-M_PI_10), (float)M_PI_10);
      Pitch_d = std::clamp(Pitch_d, (float)(-M_PI_10), (float)M_PI_10);
    
      RPY_to_Quaternion(Roll_d, Pitch_d, yaw_des);
    }
    void manual()
    {
        this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 1); 
        RCLCPP_INFO(this->get_logger(), "Manual command sent");
    }
    void position()
    {
        this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 3); 
        RCLCPP_INFO(this->get_logger(), "position command sent");
    }
    void arm()
    {
        publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0);
        RCLCPP_INFO(this->get_logger(), "Arm command sent");
    }
    void offboard()
    {
        this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6); 
        RCLCPP_INFO(this->get_logger(), "Offboard command sent");
    }
    void publish_vehicle_command(uint16_t command, float param1, float param2)
    {
        VehicleCommand msg{};
        msg.param1 = param1;
        msg.param2 = param2;
        msg.command = command;
        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        vehicle_command_publisher_->publish(msg);
    }
    void publish_offboard_control_mode()
    {
        OffboardControlMode msg{};
        msg.position = false;
        msg.velocity = false;
        msg.acceleration = false;
        msg.attitude = true;
        msg.direct_actuator = false;
        msg.thrust_and_torque = false;
        msg.body_rate = false;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        offboard_control_mode_publisher_->publish(msg);
    }

    // RPY to Quaternion conversion
    void RPY_to_Quaternion(float Roll, float Pitch, float Yaw)
    {
        float cy = cos(Yaw/2);
        float sy = sin(Yaw/2);
        float cp = cos(Pitch/2);
        float sp = sin(Pitch/2);
        float cr = cos(Roll/2);
        float sr = sin(Roll/2);

        quaternion[0] = cr * cp * cy + sr * sp * sy;
        quaternion[1] = sr * cp * cy - cr * sp * sy;
        quaternion[2] = cr * sp * cy + sr * cp * sy;
        quaternion[3] = cr * cp * sy - sr * sp * cy;
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
    rclcpp::Publisher<VehicleAttitudeSetpoint>::SharedPtr vehicle_attitude_setpoint_publisher_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_publisher_;

    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr vehicle_attitude_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::InputRc>::SharedPtr input_rc_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_subscriber_;
};

int main(int argc, char *argv[])
{
    std::cout << "Starting offboard control node..." << std::endl;
    rclcpp::init(argc, argv);

    // Create and spin the executor
    rclcpp::executors::MultiThreadedExecutor executor;
    auto node = std::make_shared<OffboardControl>();
    executor.add_node(node);


    executor.spin();  // Run the executor with multiple threads

    rclcpp::shutdown();
    return 0;
}

// ./src/quang_pkg/quang_pkg/start_micro_ros_agent.sh 
// ros2 run quang_pkg point_to_point 