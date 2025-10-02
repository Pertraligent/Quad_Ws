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
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <eigen3/Eigen/Geometry>
#include <shape_info/msg/shape_info.hpp>
#include <shape_info/msg/gimbal_attitude.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/int8_multi_array.hpp>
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
#define M_PI_20 0.15707963267948947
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
float z_ds = 0.0;
float x_des = 0.0, y_des = 0.0, z_des = 0.0;
float vx_des = 0.0, vy_des = 0.0, vz_des = 0.0;
float x_des_body = 0.0, y_des_body = 0.0;
float vx_des_body = 0.0, vy_des_body = 0.0;

float roll = 0.0, pitch = 0.0, yaw = 0.0;
float roll_des = 0.0, pitch_des = 0.0, yaw_des = 0.0;
float quaternion[4];  

int px, py, shape_id;
#define yellow_id   1
#define red_id      2
#define blue_id     3
#define heliport_id 4
int color[6] = {(int)yellow_id, (int)blue_id, (int)yellow_id, (int)red_id, (int)red_id, (int)heliport_id};
int orientations[6] = {2, 0, 1, 4, 3, 0}; // 0: horizontal, 1: vertical
unsigned int times[6] = {1500, 1300, 1000, 1200, 1200, 1200}; // ms
float x_target[6] = {8.0,       8.0,    -4.0,    -4.0,    0.0,    0.0};
float y_target[6] = {0.0,      2.0,    1.0,    -1.0,    -1.0,   0.0};

float takeoff_pos[3] = {-5.0, 0.0, 5.0};
int takeoff_index = 2;

int target_index = 0;
float offs_x[6] = {0.1,    0.0,      -0.1,    0.1,      0.05,      0.2};
float offs_y[6] = {0.3,    0.3,        0.4,    0.3,     0.15,       0.0};
bool falling = false;

float roll_gimbal, pitch_gimbal, yaw_gimbal;
float x_circle = 0.0, y_circle = 0.0;
float x_pre = 0.0, y_pre = 0.0, x_filtered = 0.0, y_filtered = 0.0, alpha = 0.5;
int rc_offboard_sw6 = 0, sw5 = 0;

unsigned int offboard_setpoint_counter_, counter_timeout, counter_delay;
// PID
float integral1_x = 0.0, integral1_y = 0.0, integral1_z = 0.0;
float integral2_x = 0.0, integral2_y = 0.0, integral2_z = 0.0;

float dt = 0.02;
// system params
float g = 9.8;
float m = 1.545;
float b = 4.6 * pow(10,-6);
float omg_max = 1200;
float f_max = 4 * b * pow(omg_max,2); 
float thrust_z = 0.5, fz = 0.0;  
float max_thrust = -0.3;
bool landed = false;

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
        shape_id_publisher_ = this->create_publisher<std_msgs::msg::Int8MultiArray>("/request_shape_id", 10);
        custom_msg_publisher_= this->create_publisher<std_msgs::msg::String>("input_topic", 10);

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


            z_ds = msg->dist_bottom;
            z_ds = -z_ds;
            // z_ds = -z_ds/(cos(roll)*cos(pitch));
          });
        // distance_sensor_subscriber_ = this->create_subscription<px4_msgs::msg::DistanceSensor>(
        // "/fmu/out/distance_sensor", qos,
        // [this](const px4_msgs::msg::DistanceSensor::UniquePtr msg) {
        //     z_ds = msg->current_distance;
        //     z_ds = -z_ds/(cos(roll)*cos(pitch));
        // });
        vehicle_status_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status", qos, 	[this](const px4_msgs::msg::VehicleStatus::UniquePtr msg) {
            armed_ = msg->arming_state ==2;  // ARMED = 2
            nav_state_ = msg->nav_state;
        });

        input_rc_subscriber_ = this->create_subscription<px4_msgs::msg::InputRc>(
          "/fmu/out/input_rc", qos,
          [this](const px4_msgs::msg::InputRc::UniquePtr msg) {
            rc_offboard_sw6 = msg->values[5];
            sw5 = msg->values[4];
            if(sw5 > 1500)
            {
                x_des_body = x_body;
                y_des_body = y_body;
                STEP = LANDING;
            }
          });

        shape_info_subscriber_ = this->create_subscription<shape_info::msg::ShapeInfo>(
        "/shape_info", qos,
        [this](const shape_info::msg::ShapeInfo::UniquePtr msg) {
            px = msg->x;
            py = msg->y;
            shape_id = msg->shape_id;
        });
        gimbal_attitude_subcriber_ = this->create_subscription<shape_info::msg::GimbalAttitude>(
        "/gimbal_attitude", qos,
        [this](const shape_info::msg::GimbalAttitude::UniquePtr msg){
            roll_gimbal = msg->roll * M_PI/180;
            pitch_gimbal = msg->pitch * M_PI/180;
            if(abs(roll_gimbal) > M_PI_10 || abs(pitch_gimbal) > M_PI_10)
            {
                // RCLCPP_INFO(this->get_logger(), "Gimbal attitude: roll = %.3f, pitch = %.3f", roll_gimbal, pitch_gimbal);
                x_des_body = x_body;
                y_des_body = y_body;
                STEP = LANDING;
            }
        });
        // vehicle_land_detected_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleLandDetected>(
        // "/fmu/out/vehicle_land_detected", qos,
        // [this](const px4_msgs::msg::VehicleLandDetected::UniquePtr msg){
        //     if(msg->landed) {
        //         landed = true;
        //         RCLCPP_INFO(this->get_logger(), "landing detected");
        //     } 
        //     else {
        //         landed = false;
        //     }
        // });

        timer_ = this->create_wall_timer(20ms, std::bind(&OffboardControl::timer_callback, this));
        offboard_setpoint_counter_ = 0;
    }

    // Timer callback function
    void timer_callback()
    {
        publish_offboard_control_mode();

        if(rc_offboard_sw6 > 1500)

			{
				offboard_setpoint_counter_++;
                counter_timeout++;
                counter_delay++;
                // if(offboard_setpoint_counter_ > 1000) // 3750x20ms = 75s
                // {
                //     RCLCPP_INFO(this->get_logger(), "Offboard setpoint timeout, switching to position mode");
                //     STEP = POSITION;
                //     offboard_setpoint_counter_ = 0;
                // }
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
                            yaw_des = 15.0*M_PI/180.0; 
                            // yaw_des = 15.0*M_PI/180.0;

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
                            if(offboard_setpoint_counter_ > 100)
                            {
                                STEP = ARM;
                            }
                        }
					break;

                    case ARM:
                        if(nav_state_ != POSITION_MODE)
                            this->position();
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
                            STEP = TAKEOFF;
                            RCLCPP_INFO(this->get_logger(), "Offboard Mode");
                            offboard_setpoint_counter_ = 0;
                            z_des = 0.0f;
                            x_des_body = 0.0;
                            y_des_body = 0.0;
                        }
                    break;
                    // case POSITION:
                    //     if(nav_state_ != OFFBOARD_MODE)	
                    //         this->offboard();
                    //     else
                    //         STEP = ARM;
                    
                    // break;
                    // case ARM:
                    //     if(!armed_)
                    //     {
                    //         this->arm();
                    //         offboard_setpoint_counter_ = 0;
                    //     }
                    //     else
                    //     {
                    //         RCLCPP_INFO(this->get_logger(), "vehicle armed");
                    //         if(offboard_setpoint_counter_ > 100)
                    //         {
                    //             STEP = TAKEOFF;
                    //             RCLCPP_INFO(this->get_logger(), "Takeoff Mode");
                    //             offboard_setpoint_counter_ = 0;
                    //             z_des = -3.8f; // takeoff height
                    //             x_des_body = 0.0;
                    //             y_des_body = 0.0;
                    //         }
                    //     }
                    // break;
                    case TAKEOFF:
                    {
                        if(z_des > -3.8f)
                            z_des = z_des - 0.02f; // takeoff height

                        takeoff(z_des);
                        RCLCPP_INFO(this->get_logger(), "Vehicle takeoff, z_des = %.3f", z_des);
                        body_xy(0.0, 0.0, x_body, y_body);
                        publish_vehicle_attitude_setpoint();
                        if(offboard_setpoint_counter_ > 300) // delay 50x20ms = 1s 
                        {
                            STEP = OFFBOARD;
                            offboard_setpoint_counter_ = 0;                     
                            x_des_body = x_target[target_index];
                            y_des_body = y_target[target_index] - takeoff_pos[takeoff_index];
                            counter_timeout = 0;
                            
                        }
                    }
                    break;
                    case OFFBOARD:

                        switch (target_index)
                        {
                            case 0: 
                                request_shape_id(color[target_index], orientations[target_index]);
                                takeoff(z_des);
                                if(shape_id == color[target_index] && counter_timeout > 300)
                                {
                                    x_circle = -z_ds * tan(((float)px/240)*48*M_PI/180 - pitch_gimbal) - offs_x[target_index];
                                    y_circle = -z_ds * tan(((float)py/320)*64*M_PI/180 - roll_gimbal) - offs_y[target_index];
                                    RCLCPP_INFO(this->get_logger(), "x_circle = %.3f, y_circle = %.3f", x_circle, y_circle);

                                    Controller_xy(x_circle, y_circle, 0.0, 0.0);
                                    if(abs(x_circle) > 0.15 || abs(x_circle) > 0.15)
                                    {
                                        offboard_setpoint_counter_ = 0;
                                    }
                                    else
                                    {
                                        if(offboard_setpoint_counter_ > 100 && falling == false)
                                        {
                                            servo(std::to_string(target_index + 1));
                                            // servo("2");
                                            falling = true;
                                            RCLCPP_INFO(this->get_logger(), "Falling detected, switching to next target");
                                            offboard_setpoint_counter_ = 0;
                                            counter_delay = 0;    
                                        }
                                    }
                                }
                                else
                                {
                                    body_xy(x_des_body, y_des_body, x_body, y_body);
                                    offboard_setpoint_counter_ = 0;
                                }
                                if(counter_timeout > times[target_index] && falling == false) // delay 500x20ms = 10s 
                                {
                                    servo(std::to_string(target_index + 1));
                                    // servo("2");
                                    falling = true;
                                    RCLCPP_INFO(this->get_logger(), "Timeout, switching to next target");
                                    offboard_setpoint_counter_ = 0;
                                    counter_delay = 0;                                        
                                }
                                if(falling == true && counter_delay > 50)
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index++;
                                    counter_timeout = 0;
                                    x_des_body = x_body + x_target[target_index];
                                    y_des_body = y_body + y_target[target_index];
                                    falling = false;
                                    integral1_x = 0.0; integral1_y = 0.0;
                                    integral2_x = 0.0; integral2_y = 0.0;
                                }
                                publish_vehicle_attitude_setpoint();
                            break;

                            case 1: 
                                request_shape_id(color[target_index], orientations[target_index]);
                                takeoff(z_des);
                                if(shape_id == color[target_index] && counter_timeout > 100)
                                {
                                    x_circle = -z_ds * tan(((float)px/240)*48*M_PI/180 - pitch_gimbal) - offs_x[target_index];
                                    y_circle = -z_ds * tan(((float)py/320)*64*M_PI/180 - roll_gimbal) - offs_y[target_index];
                                    RCLCPP_INFO(this->get_logger(), "x_circle = %.3f, y_circle = %.3f", x_circle, y_circle);

                                    Controller_xy(x_circle, y_circle, 0.0, 0.0);

                                    if(abs(x_circle) > 0.08 || abs(x_circle) > 0.08)
                                    {
                                        offboard_setpoint_counter_ = 0;
                                    }
                                    else
                                    {
                                        if(offboard_setpoint_counter_ > 100 && falling == false)
                                        {
                                            servo(std::to_string(target_index + 1));
                                            // servo("3");

                                            falling = true;
                                            RCLCPP_INFO(this->get_logger(), "Falling detected, switching to next target");
                                            offboard_setpoint_counter_ = 0;
                                            counter_delay = 0;    
                                        }
                                    }
                                }
                                else
                                {
                                    body_xy(x_des_body, y_des_body, x_body, y_body);
                                    offboard_setpoint_counter_ = 0;
                                }
                                if(counter_timeout > times[target_index] && falling == false) // delay 500x20ms = 10s 
                                {
                                    servo(std::to_string(target_index + 1));
                                    // servo("3");
                                    falling = true;
                                    RCLCPP_INFO(this->get_logger(), "Timeout, switching to next target");
                                    offboard_setpoint_counter_ = 0;
                                    counter_delay = 0;                                        
                                }
                                if(falling == true && counter_delay > 50)
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index++;
                                    counter_timeout = 0;
                                    x_des_body = x_body + x_target[target_index];
                                    y_des_body = y_body + y_target[target_index];
                                    falling = false;
                                    integral1_x = 0.0; integral1_y = 0.0;
                                    integral2_x = 0.0; integral2_y = 0.0;
                                }
                                publish_vehicle_attitude_setpoint();
                            break;

                            case 2: 
                                request_shape_id(color[target_index], orientations[target_index]);
                                takeoff(z_des);
                                if(shape_id == color[target_index] && counter_timeout > 100)
                                {
                                    x_circle = -z_ds * tan(((float)px/240)*48*M_PI/180 - pitch_gimbal) - offs_x[target_index];
                                    y_circle = -z_ds * tan(((float)py/320)*64*M_PI/180 - roll_gimbal) - offs_y[target_index];
                                    RCLCPP_INFO(this->get_logger(), "x_circle = %.3f, y_circle = %.3f", x_circle, y_circle);

                                    Controller_xy(x_circle, y_circle, 0.0f, 0.0f);

                                    if(abs(x_circle) > 0.15 || abs(x_circle) > 0.15)
                                    {
                                        offboard_setpoint_counter_ = 0;
                                    }
                                    else
                                    {
                                        if(offboard_setpoint_counter_ > 100 && falling == false)
                                        {
                                            servo(std::to_string(target_index + 1));
                                            // servo("5");
                                            falling = true;
                                            RCLCPP_INFO(this->get_logger(), "Falling detected, switching to next target");
                                            offboard_setpoint_counter_ = 0;
                                            counter_delay = 0;    
                                        }
                                    }
                                }
                                else
                                {
                                    body_xy(x_des_body, y_des_body, x_body, y_body);
                                    offboard_setpoint_counter_ = 0;
                                }
                                if(counter_timeout > times[target_index] && falling == false) // delay 500x20ms = 10s 
                                {
                                    servo(std::to_string(target_index + 1));
                                    // servo("5");
                                    falling = true;
                                    RCLCPP_INFO(this->get_logger(), "Timeout, switching to next target");
                                    offboard_setpoint_counter_ = 0;
                                    counter_delay = 0;                                        
                                }
                                if(falling == true && counter_delay > 50)
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index++;
                                    counter_timeout = 0;
                                    x_des_body = x_body + x_target[target_index];
                                    y_des_body = y_body + y_target[target_index];
                                    falling = false;
                                    integral1_x = 0.0; integral1_y = 0.0;
                                    integral2_x = 0.0; integral2_y = 0.0;
                                }
                                publish_vehicle_attitude_setpoint();
                            break;

                            case 3: 
                                request_shape_id(color[target_index], orientations[target_index]);
                                takeoff(z_des);
                                if(shape_id == color[target_index] && counter_timeout > 150)
                                {
                                    x_circle = -z_ds * tan(((float)px/240)*48*M_PI/180 - pitch_gimbal) - offs_x[target_index];
                                    y_circle = -z_ds * tan(((float)py/320)*64*M_PI/180 - roll_gimbal) - offs_y[target_index];
                                    RCLCPP_INFO(this->get_logger(), "x_circle = %.3f, y_circle = %.3f", x_circle, y_circle);

                                    Controller_xy(x_circle, y_circle, 0.0, 0.0);

                                    if(abs(x_circle) > 0.1 || abs(x_circle) > 0.1)
                                    {
                                        offboard_setpoint_counter_ = 0;
                                    }
                                    else
                                    {
                                        if(offboard_setpoint_counter_ > 100 && falling == false)
                                        {
                                            servo(std::to_string(target_index + 1));
                                            // servo("1");

                                            falling = true;
                                            RCLCPP_INFO(this->get_logger(), "Falling detected, switching to next target");
                                            offboard_setpoint_counter_ = 0;
                                            counter_delay = 0;    
                                        }
                                    }
                                }
                                else
                                {
                                    body_xy(x_des_body, y_des_body, x_body, y_body);
                                    offboard_setpoint_counter_ = 0;
                                }
                                if(counter_timeout > times[target_index] && falling == false) // delay 500x20ms = 10s 
                                {
                                    servo(std::to_string(target_index + 1));
                                    // servo("1");
                                    falling = true;
                                    RCLCPP_INFO(this->get_logger(), "Timeout, switching to next target");
                                    offboard_setpoint_counter_ = 0;
                                    counter_delay = 0;                                        
                                }
                                if(falling == true && counter_delay > 50)
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index++;
                                    counter_timeout = 0;
                                    x_des_body = x_body + x_target[target_index];
                                    y_des_body = y_body + y_target[target_index];
                                    falling = false;
                                    integral1_x = 0.0; integral1_y = 0.0;
                                    integral2_x = 0.0; integral2_y = 0.0;
                                }
                                publish_vehicle_attitude_setpoint();
                            break;

                            case 4: 
                                request_shape_id(color[target_index], orientations[target_index]);
                                takeoff(z_des);
                                if(shape_id == color[target_index] && counter_timeout > 100)
                                {
                                    x_circle = -z_ds * tan(((float)px/240)*48*M_PI/180 - pitch_gimbal) - offs_x[target_index];
                                    y_circle = -z_ds * tan(((float)py/320)*64*M_PI/180 - roll_gimbal) - offs_y[target_index];
                                    RCLCPP_INFO(this->get_logger(), "x_circle = %.3f, y_circle = %.3f", x_circle, y_circle);

                                    Controller_xy(x_circle, y_circle, 0.0, 0.0);
                                    if(abs(x_circle) > 0.08 || abs(x_circle) > 0.08)
                                    {
                                        offboard_setpoint_counter_ = 0;
                                    }
                                    else
                                    {
                                        if(offboard_setpoint_counter_ > 100 && falling == false)
                                        {
                                            servo(std::to_string(target_index + 1));
                                            // servo("4");

                                            falling = true;
                                            RCLCPP_INFO(this->get_logger(), "Falling detected, switching to next target");
                                            offboard_setpoint_counter_ = 0;
                                            counter_delay = 0;    
                                        }
                                    }
                                }
                                else
                                {
                                    body_xy(x_des_body, y_des_body, x_body, y_body);
                                    offboard_setpoint_counter_ = 0;
                                }
                                if(counter_timeout > times[target_index] && falling == false) // delay 500x20ms = 10s 
                                {
                                    servo(std::to_string(target_index + 1));
                                    // servo("4");
                                    falling = true;
                                    RCLCPP_INFO(this->get_logger(), "Timeout, switching to next target");
                                    offboard_setpoint_counter_ = 0;
                                    counter_delay = 0;                                        
                                }
                                if(falling == true && counter_delay > 50)
                                {
                                    offboard_setpoint_counter_ = 0;
                                    target_index++;
                                    // STEP = LANDING;
                                    counter_timeout = 0;
                                    x_des_body = x_body + x_target[target_index];
                                    y_des_body = y_body + y_target[target_index];
                                    falling = false;
                                    integral1_x = 0.0; integral1_y = 0.0;
                                    integral2_x = 0.0; integral2_y = 0.0;
                                }
                                publish_vehicle_attitude_setpoint();

                            break;

                            case 5: 
                                request_shape_id(color[target_index], orientations[target_index]);
                                takeoff(z_des);
                                if(shape_id == color[target_index] && counter_timeout > 300)
                                {
                                    x_circle = -z_ds * tan(((float)px/240)*48*M_PI/180 - pitch_gimbal) - offs_x[target_index];
                                    y_circle = -z_ds * tan(((float)py/320)*64*M_PI/180 - roll_gimbal) - offs_y[target_index];
                                    RCLCPP_INFO(this->get_logger(), "x_circle = %.3f, y_circle = %.3f", x_circle, y_circle);

                                    Controller_xy(x_circle, y_circle, 0.0, 0.0);
                                    if(abs(x_circle) > 0.1 || abs(x_circle) > 0.1)
                                    {
                                        offboard_setpoint_counter_ = 0;
                                    }
                                    else
                                    {
                                        if(offboard_setpoint_counter_ > 20 && falling == false)
                                        {
                                            STEP = LANDING;
                                            falling = true;
                                            RCLCPP_INFO(this->get_logger(), "heliport detect, landing at current position");
                                            offboard_setpoint_counter_ = 0;
                                            counter_delay = 0; 
                                            x_des_body = x_body; 
                                            y_des_body = y_body;
                                            z_des = 0.0; // landing height     
                                        }
                                    }
                                }
                                else
                                {
                                    body_xy(0.0, -0.5, x_body, y_body);
                                    offboard_setpoint_counter_ = 0;

                                }
                                RCLCPP_INFO(this->get_logger(), "x_body = %.3f, y_body = %.3f", x_body, y_body);

                                if(counter_timeout > times[target_index] && falling == false) // delay 500x20ms = 10s 
                                {
                                    STEP = LANDING;
                                    falling = true;
                                    RCLCPP_INFO(this->get_logger(), "Timeout, landing at current position");
                                    offboard_setpoint_counter_ = 0;
                                    counter_delay = 0;           
                                    x_des_body = x_body; 
                                    y_des_body = y_body;
                                    // z_des = 0.0; // landing height                             
                                }
                                publish_vehicle_attitude_setpoint();
                            break;
                        }
                    break;

                    case LANDING: 
                    {
                        RCLCPP_INFO(this->get_logger(), "Landing..., z = %.3f", z_ds);
                        landing(0.0f);
                        body_xy(x_des_body, y_des_body, x_body, y_body);
                        publish_vehicle_attitude_setpoint();
                    }
                    break;                    
                }
            }
        else	
        {
            this->position();
            RCLCPP_INFO(this->get_logger(), "z = %.3f, x_body = %.3f, y_body = %.3f, yaw = %.3f", z_ds, x_body, y_body, yaw);
            request_shape_id(4,0);
        }
    }
    
    void servo(std::string data_input)
    {
        std_msgs::msg::String msg;
        msg.data = data_input;
        custom_msg_publisher_->publish(msg);
    }
    void request_shape_id(std::int8_t id, std::int8_t ori)
    {
        std_msgs::msg::Int8MultiArray msg;
        msg.data.push_back(id);
        msg.data.push_back(ori);
        shape_id_publisher_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Request shape id: %d, orientation: %d", id, ori);
    }
    void landing(float z_des_)
    {
        float wn = 2.5;
        float shi = 0.8;
        float kp1 = 2*wn*shi;
        float kp2 = wn/(2*shi);
        if(z_ds < -0.45) 
        {
            float vz_des_ = std::clamp(kp2*(z_des_ - z_ds), -0.5f, 0.4f);
            fz = ((g - kp1*(vz_des_ - vz)) * m) / (cos(roll) * cos(pitch));
            thrust_z = std::clamp(-fz/f_max, -0.7f, -0.4f);
        }
        else 
        {
            float vz_des_ = std::clamp(kp2*(z_des_ - z_ds), -0.5f, 0.7f);
            fz = ((g - kp1*(vz_des_ - vz)) * m) / (cos(roll) * cos(pitch));
            thrust_z = std::clamp(-fz/f_max, -0.7f, -0.1f);
            if(z_ds > -0.22)
            {
                thrust_z = 0.0;
                RCLCPP_INFO(this->get_logger(), "Thrust = 0.0, landing");
            }
        }
    }

    void takeoff(float z_des_)
    {
        float wn = 2.5;
        float shi = 0.8;
        float kp1 = 2*wn*shi;
        float kp2 = wn/(2*shi);

        float vz_des_ = std::clamp(kp2*(z_des_ - z_ds), -0.5f, 0.5f);
        fz = ((g - kp1*(vz_des_ - vz)) * m) / (cos(roll) * cos(pitch));
        thrust_z = std::clamp(-fz/f_max, -0.7f, -0.4f);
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
        integral = std::clamp(integral, -2.5f, 2.5f);
        return PID;
    }
    
    float PID_outter(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral)
    {
        float err = DesiredValue - CurrentValue;
        float PID = Kp * err + ki * integral;
        integral += err * dt;
        integral = std::clamp(integral, -3.0f, 3.0f);
        return PID;
    }
    void Controller_z(float DesiredValue, float max_thrust_ = -0.3, float min_thrust_ = -0.7)
    {
      float wn = 3.5;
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

    void Controller_xy(float x_filtered_, float y_filtered_, float x_des_, float y_des_)
    {
      float wn = 0.9;
      float shi = 0.85;
      float kp1 = 2*wn*shi;
      float kp2 = wn/(2*shi);
      float ki1 = 0.08;
      float ki2 = 0.1;
      
      float ux1 = PID_inner(std::clamp(PID_outter(x_des_, x_filtered_, kp2, ki2, integral2_x), -1.5f, 1.5f), vx_body, kp1, ki1, integral1_x);
      float uy1 = PID_inner(std::clamp(PID_outter(y_des_, y_filtered_, kp2, ki2, integral2_y), -1.5f, 1.5f), vy_body, kp1, ki1, integral1_y);

      float ux = -(ux1 * m) / fz;
      float uy = -(uy1 * m) / fz;
    
      float Roll_d = asin(std::clamp(-uy, -1.0f, 1.0f));
      float Pitch_d = asin(std::clamp(ux, -1.0f, 1.0f));
    
      Roll_d = std::clamp(Roll_d, (float)(-M_PI_25), (float)M_PI_25);
      Pitch_d = std::clamp(Pitch_d, (float)(-M_PI_25), (float)M_PI_25);
    
      RPY_to_Quaternion(Roll_d, Pitch_d, yaw_des);
    }
    void body_xy(float x_des_, float y_des_, float x_current_, float y_current_)
    {
      float wn = 1.2;
      float shi = 0.85;
      float kp1 = 2*wn*shi;
      float kp2 = wn/(2*shi);
      float ki1 = 0.0;
      float ki2 = 0.0;

      float vxy_max = 1.2f; // m/s
      float vx_des_ = PID_outter(x_des_, x_current_, kp2, ki2, integral2_x);
      float vy_des_ = PID_outter(y_des_, y_current_, kp2, ki2, integral2_y);
      float v_norm = sqrt(vx_des_ * vx_des_ + vy_des_ * vy_des_);
        if(v_norm > vxy_max) // limit the velocity to 0.5 m/s
        {
            vx_des_ = (vx_des_ / v_norm) * vxy_max;
            vy_des_ = (vy_des_ / v_norm) * vxy_max;
        }
      float ux1 = PID_inner(vx_des_, vx_body, kp1, ki1, integral1_x);
      float uy1 = PID_inner(vy_des_, vy_body, kp1, ki1, integral1_y);

      
  
      float ux = -(ux1 * m) / fz;
      float uy = -(uy1 * m) / fz;
    
      float Roll_d = asin(std::clamp(-uy, -1.0f, 1.0f));
      float Pitch_d = asin(std::clamp(ux, -1.0f, 1.0f));
    
      Roll_d = std::clamp(Roll_d, (float)(-M_PI_20), (float)M_PI_20);
      Pitch_d = std::clamp(Pitch_d, (float)(-M_PI_20), (float)M_PI_20);
    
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
    rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr shape_id_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr custom_msg_publisher_;

    rclcpp::Subscription<px4_msgs::msg::DistanceSensor>::SharedPtr distance_sensor_subscriber_;
    rclcpp::Subscription<shape_info::msg::GimbalAttitude>::SharedPtr gimbal_attitude_subcriber_;
    rclcpp::Subscription<shape_info::msg::ShapeInfo>::SharedPtr shape_info_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr vehicle_attitude_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::InputRc>::SharedPtr input_rc_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr vehicle_land_detected_subscriber_;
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