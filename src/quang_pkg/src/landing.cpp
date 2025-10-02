#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/input_rc.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/distance_sensor.hpp>
#include <px4_msgs/msg/battery_status.hpp>

#include <eigen3/Eigen/Geometry>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/int8_multi_array.hpp>
#include <std_msgs/msg/int16_multi_array.hpp>

#include <shape_info/msg/shape_info.hpp>
#include <shape_info/msg/gimbal_attitude.hpp>

#include <rclcpp/rclcpp.hpp>
#include <stdint.h>

#include <chrono>
#include <iostream>
#include <fstream>
#include <cmath>
#include <iomanip>
#include <csignal>

#include "kalman_filter.h"

#define M_PI 3.14159265358979323846
#define M_PI_6 0.52359877559829887308
#define M_PI_8 0.39269908169
#define M_PI_10 0.3141592653589793238
#define M_PI_15 0.20943951023931953
#define R2D 57.2957795130823208768
#define D2R 0.01745329251994329577
#define OFFBOARD_MODE 14
unsigned int counter_ = 0;
bool armed_;
unsigned int nav_state_;
int rc_offboard_sw6 = 0;

float x = 0.0, y = 0.0, z = 0.0;
float vx = 0.0, vy = 0.0, vz = 0.0;
float ax = 0.0, ay = 0.0, az = 0.0;
float x_body = 0.0, y_body = 0.0;
float vx_body = 0.0, vy_body = 0.0;
float ax_body = 0.0, ay_body = 0.0;
float z_ds = 0.0;
float x_des = 0.0, y_des = 0.0, z_des = 0.0;

float roll = 0.0, pitch = 0.0, yaw = 0.0;
float roll_des = 0.0, pitch_des = 0.0, yaw_des = 0.0;
float quaternion[4]; 

int px, py;
float roll_gimbal, pitch_gimbal, yaw_gimbal;
float lp_valid = 0, x_circle = 0.0, y_circle = 0.0;
float x_pre = 0.0, y_pre = 0.0, x_filtered = 0.0, y_filtered = 0.0;

float x_p = 0.0, y_p = 0.0, vx_p = 0.0, vy_p = 0.0, ax_p = 0.0, ay_p = 0.0;
float dt = 0.02;
// system params
float g = 9.8066;
float m = 3.120;
// float b = 8.54858 * pow(10,-6);
// float omg_max = 1500;
float f_max = 4*2.200*g; //86.298
float f_min = 1.0f; 
float thrust_z = 0.0, fz = 0.0;
float batt_remain = 0.0f, batt_volt = 0.0f;
// SMC Z
float lamda_z = 2.0, k_z = 3.0;
float zd_pre = 0.0, zd_dot = 0.0, zd_dot_pre = 0.0, zd_2dot = 0.0;
float e_z = 0.0, e_z_dot = 0.0;
float s_z = 0.0, s_z_dot = 0.0;
// ISMC Z
float lamda_iz = 3.5, k_iz = 5.5, c_z = 1.0; // ISMC constant
float integral1_x = 0.0, integral1_y = 0.0, integral1_z = 0.0;
float integral2_x = 0.0, integral2_y = 0.0, integral2_z = 0.0;
// SMC XY
float lamda_xy = 1.3, k_xy = 2.5;
float xd_pre = 0.0, yd_pre = 0.0;
float xd_dot = 0.0, yd_dot = 0.0, xd_dot_pre = 0.0, yd_dot_pre = 0.0;
float xd_2dot = 0.0, yd_2dot = 0.0;
float e_x = 0.0, e_y = 0.0;
float e_x_dot = 0.0, e_y_dot = 0.0;
float s_x = 0.0, s_y = 0.0;

float lamda_ixy = 1.2, k_ixy = 1.2, c = 1.2; // for ismc

// FTDO
float z_hat = 0, dz_hat = 0.0, dz_hat_dot = 0.0;
float lamda_z0 = 10.0, lamda_z1 = 2.0, lamda_z2 = 1.0, L_z = 1.0;

float y_hat = 0, dy_hat = 0.0, dy_hat_dot = 0.0;
float x_hat = 0, dx_hat = 0.0, dx_hat_dot = 0.0;
float lamda_xy0 = 6, lamda_xy1 =  3.0, lamda_xy2 = 0.3, L_xy = 1.0;

// NTSMC
float beta_z = 4.0, alpha_z = 0.3, k1_z_nt = 1.0, k2_z_nt = 5.0;
float p_z = 5, q_z = 3;

float beta_xy = 2.0, alpha_xy = 0.5, k1_xy_nt = 1.0, k2_xy_nt = 1.0;
float p_xy = 5, q_xy = 3;

std::string filepath = "log/landing_log.csv";
std::ofstream csv_file(filepath);
auto start_time = std::chrono::steady_clock::now();

using namespace std::chrono_literals;
using namespace px4_msgs::msg;
AlphaBetaGamma2D filter(0.033f);
class OffboardControl : public rclcpp::Node
{
public:
    OffboardControl() : Node("offboard")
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

            roll = atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
            pitch = asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
            yaw = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
          });

        vehicle_local_position_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
          "/fmu/out/vehicle_local_position", qos,
          [this](const px4_msgs::msg::VehicleLocalPosition::UniquePtr msg) {
            x = msg->x; y = msg->y; 
            x_body = x*cos(yaw) + y*sin(yaw);
            y_body = -x*sin(yaw) + y*cos(yaw);

            
            vx = msg->vx; vy = msg->vy; 
            vx_body = vx*cos(yaw) + vy*sin(yaw);
            vy_body = -vx*sin(yaw) + vy*cos(yaw);

            ax = msg->ax; ay = msg->ay; 
            ax_body = ax*cos(yaw) + ay*sin(yaw);
            ay_body = -ax*sin(yaw) + ay*cos(yaw);

            z = msg->z; vz = msg->vz; az = msg->az;
            z_ds = msg->dist_bottom;
            z_ds = -z_ds;
          });
        
        vehicle_status_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status", qos, 	[this](const px4_msgs::msg::VehicleStatus::UniquePtr msg) {
            armed_ = msg->arming_state == 2;  // ARMED = 2
            nav_state_ = msg->nav_state;
        });
        input_rc_subscriber_ = this->create_subscription<px4_msgs::msg::InputRc>(
          "/fmu/out/input_rc", qos,
          [this](const px4_msgs::msg::InputRc::UniquePtr msg) {
            rc_offboard_sw6 = msg->values[5];
        });
        battery_status_subcriber_ = this->create_subscription<px4_msgs::msg::BatteryStatus>(
            "/fmu/out/battery_status", qos,
            [this](const px4_msgs::msg::BatteryStatus::UniquePtr msg){
                batt_remain = msg->remaining;
                batt_volt = msg->voltage_v;
        });
        gimbal_attitude_subcriber_ = this->create_subscription<shape_info::msg::GimbalAttitude>(
        "/gimbal_attitude", qos,
        [this](const shape_info::msg::GimbalAttitude::UniquePtr msg){
            roll_gimbal = msg->roll * D2R;
            pitch_gimbal = msg->pitch * D2R;
        });
         lp_info_subcriber_ = this->create_subscription<std_msgs::msg::Int16MultiArray>(
        "/lp_info", qos, 	[this](const std_msgs::msg::Int16MultiArray::UniquePtr msg) {
            lp_valid = msg->data[0];
            if(msg->data[0] == 1)
            {
                px = msg->data[1];
                py = msg->data[2];
                x_circle = (-z_ds + 1.0f) * tan(((float)px/300)*0.7 + pitch_gimbal*1.0);
                y_circle = (-z_ds + 1.0f) * tan(((float)py/200)*0.9 - roll_gimbal*1.0);
                Eigen::Vector2f meas(x_circle, y_circle);  
                filter.predict();
                filter.update(meas);
                auto state = filter.getState();
                x_p = state[0]; y_p = state[1]; vx_p = state[2]; vy_p = state[3]; ax_p = state[4]; ay_p = state[5];
            }
            else
            {
                px = 0;
                py = 0;
                x_circle = 0.0;
                y_circle = 0.0;
            }
            // RCLCPP_INFO(this->get_logger(), "px = %.3f, py = %.3f", px, py);
        }); 
        timer1_ = this->create_wall_timer(20ms, std::bind(&OffboardControl::timer_callback1, this));
        timer2_ = this->create_wall_timer(20ms, std::bind(&OffboardControl::timer_callback2, this));

    }
    void timer_callback2()
    {
        // std::cout << "\n-----------------" << std::endl;
        if(rc_offboard_sw6 > 1500)
        {
            std::cout   << "\n x_body   \t" << x_body
                        << "\n y_body   \t" << y_body
                        << "\n x_des    \t" << x_des
                        << "\n y_des    \t" << y_des
                        << "\n fz     \t" << fz
                        << "\n z_des    \t" << z_des 
                        << "\n z_ds     \t" << z_ds   
                        << "\n batt_remain    \t" << batt_remain
                        << "\n batt_volt    \t" << batt_volt
                        << "\n-----------------" << std::endl;

            auto now = std::chrono::steady_clock::now();
            float time_sec = std::chrono::duration<float>(now - start_time).count();
            csv_file << std::fixed << std::setprecision(4)
                << time_sec << ","
                << x_des << "," << y_des << "," << x_body << "," << y_body << "," << vx_body << "," << vy_body << "," << ax_body << "," << ay_body << ","
                // << lp_valid << "," << x_circle << "," << y_circle << "," << x_p << "," << y_p << "," << vx_p << "," << vy_p << "," << ax_p << "," << ay_p << ","
                << x_body + x_p  << "," << y_circle + y_p << "," << vx_body + vx_p << "," << vy_body + vy_p << "," << ax_body + ax_p<< "," << ay_body + ay_p<< ","
                << roll*R2D << "," << pitch*R2D  << "," << yaw*R2D  << "," << roll_des*R2D  << "," << pitch_des*R2D  << "," << yaw_des*R2D  << "," 
                << fz*sin(-pitch)  << "," << fz*sin(roll)  << "," << fz  << "," << thrust_z << "," << batt_remain << "," << batt_volt << "," << s_x << "," << s_y << "," << s_z << ","  
                << g*m << "," << z_des << "," << z_ds  << "," << vz  << "," 
                << z_hat  << "," << dz_hat*m << "," << dz_hat_dot << "," 
                << x_hat  << "," << dx_hat << "," << dx_hat_dot << "," << y_hat  << "," << dy_hat << "," << dy_hat_dot << "," 
                << dx_hat*m  << "," << -1.0*vx_body << "," 
                << "\n";   
        }
    }
    void timer_callback1()
    {
        publish_offboard_control_mode();
        if(rc_offboard_sw6 > 1500)
        {
            ftdo_z();
            pid_z(z_des);
            pid_xy(x_des, y_des);

            // smc_z(z_des);
            // smc_xy(x_des, y_des, 0.0, 0.0, 0.0, 0.0);
            // ismc_z(z_des);
            this->publish_vehicle_attitude_setpoint();
        }
        else
        {
            yaw_des = yaw;
            z_des = z_ds;
            x_des = x_body + 0.0f;
            y_des = y_body;
            RCLCPP_INFO(this->get_logger(), "z = %.3f, batt_remain = %.3f, batt_volt = %.3f, yaw = %.3f", z_ds, batt_remain, batt_volt, yaw*R2D);
        }

        counter_++;
    }
    float sign(float value) 
    { 
        return (value > 0) - (value < 0);
    }    
    float sat(float value)
    {
        return std::clamp(value, -1.0f, 1.0f);
    }
    void pid_z(float DesiredValue)
    {
      float wn = 2.0; // Natural frequency
      float shi = 0.90; // Damping ratio
      float kp1 = 2*wn*shi;
      float kp2 = wn/(2*shi);
    
      float vz_des_ = kp2 * (DesiredValue - z_ds);
      fz = std::clamp(((g - kp1*(vz_des_ - vz)) * m) / (cos(roll) * cos(pitch)), 0.001, (double)f_max);

      float thrust = -(fz - f_min)/(f_max - f_min);
      thrust_z = thrust*cos(roll)*cos(pitch) - (1.0f - batt_remain)/12.5f;
    }
    void smc_z(float DesiredValue)
    {
        zd_dot = (DesiredValue - zd_pre) / dt;
        zd_2dot = (zd_dot - zd_dot_pre) / dt;

        e_z = DesiredValue - z_ds;
        e_z_dot = zd_dot - vz;

        s_z = e_z_dot + lamda_z * e_z;

        float u1 = (g - zd_2dot - lamda_z * e_z_dot - k_z * sat(s_z)) * m / (cos(roll) * cos(pitch));
        fz = std::clamp(u1, 0.001f, f_max);
        
        // float thrust = -fz/f_max;
        thrust_z = -fz/f_max * cos(roll) * cos(pitch);

        zd_pre = DesiredValue;
        zd_dot_pre = zd_dot;
    } 
    void ismc_z(float DesiredValue)
    {
        zd_dot = (DesiredValue - zd_pre) / dt;
        zd_2dot = (zd_dot - zd_dot_pre) / dt;

        e_z = DesiredValue - z_ds;
        e_z_dot = zd_dot - vz;
        integral1_z = std::clamp(integral1_z + e_z * dt, -2.0f, 2.0f);
        s_z = e_z_dot + lamda_iz*e_z + c_z*integral1_z;

        float u1 = (g - zd_2dot - lamda_iz*e_z_dot - c_z*e_z - k_iz*sat(s_z)) * m / (cos(roll)*cos(pitch));

        fz = std::clamp(u1, 0.01f, f_max);
        // float thrust = -fz/f_max;
        thrust_z = -fz/f_max * cos(roll) * cos(pitch);
        
        zd_pre = DesiredValue;
        zd_dot_pre = zd_dot;
    }
    void ntsmc_z(float DesiredValue)
    {
        zd_dot = (DesiredValue - zd_pre) / dt;
        zd_2dot = (zd_dot - zd_dot_pre) / dt;

        e_z = z_ds - DesiredValue;
        e_z_dot = vz - zd_dot;
  
        s_z = e_z + (std::pow(abs(e_z_dot),p_z/q_z))*sat(e_z_dot/0.05f)/beta_z;
        float temp1 = std::pow(abs(e_z_dot), 2 - (p_z/q_z))*sat(e_z_dot/0.05f)*beta_z*q_z/p_z;
        float temp2 =  k2_z_nt*sat(s_z/0.05f)*std::pow(abs(s_z), alpha_z);
        float temp3 = dz_hat + k1_z_nt*s_z;
        float u1 = (g - zd_2dot + temp1 + temp2 + temp3) * m / (cos(roll)*cos(pitch));
        
        fz = std::clamp(u1, 0.01f, f_max);
        // float thrust = -fz/f_max;
        // if(z_des == 1.0f)
        //     thrust = 0.0f; // hover at 1.0m
        thrust_z = -fz/f_max*cos(roll)*cos(pitch);
        
        zd_pre = DesiredValue;
        zd_dot_pre = zd_dot;
    }
    void ftdo_z()
    {
        float e0 = z_hat - vz;
        float v0 = -lamda_z0*std::pow(L_z, 1.0f/3.0f)*std::pow(abs(e0), 2.0f/3.0f)*sign(e0) + dz_hat;
        float e1 = dz_hat - v0;
        float v1 = -lamda_z1*std::pow(L_z, 1.0f/2.0f)*std::pow(abs(e1), 1.0f/2.0f)*sign(e1) + dz_hat_dot;
        float e2 = dz_hat_dot - v1;
        float v2 = -lamda_z2*L_z*sign(e2);

        z_hat = z_hat + (v0 + g - fz*cos(roll)*cos(pitch)/m) * dt;
        dz_hat = dz_hat + v1*dt;
        dz_hat_dot = dz_hat_dot + v2*dt;
    }
    void ftdo_xy()
    {
        float e0 = y_hat - vy_body;
        float v0 = -lamda_xy0*std::pow(L_xy, 1.0f/3.0f)*std::pow(abs(e0), 2.0f/3.0f)*sign(e0) + dy_hat;
        float e1 = dy_hat - v0;
        float v1 = -lamda_xy1*std::pow(L_xy, 1.0f/2.0f)*std::pow(abs(e1), 1.0f/2.0f)*sign(e1) + dy_hat_dot;
        float e2 = dy_hat_dot - v1;
        float v2 = -lamda_xy2*L_xy*sign(e2);

        y_hat = y_hat + (v0 + fz*sin(roll)/m - 0.0*vy_body) * dt;
        dy_hat = dy_hat + v1*dt;
        dy_hat_dot = dy_hat_dot + v2*dt;

        float e3 = x_hat - vx_body;
        float v3 = -lamda_xy0*std::pow(L_xy, 1.0f/3.0f)*std::pow(abs(e3), 2.0f/3.0f)*sign(e3) + dx_hat;
        float e4 = dx_hat - v3;
        float v4 = -lamda_xy1*std::pow(L_xy, 1.0f/2.0f)*std::pow(abs(e4), 1.0f/2.0f)*sign(e4) + dx_hat_dot;
        float e5 = dx_hat_dot - v4;
        float v5 = -lamda_xy2*L_xy*sign(e5);
        x_hat = x_hat + (v3 - fz*sin(pitch)/m - 0.0*vx_body) * dt;
        dx_hat = dx_hat + v4*dt;
        dx_hat_dot = dx_hat_dot + v5*dt;
    }
    void ismc_xy(float x_des_, float y_des_, float vx_d, float vy_d, float ax_d, float ay_d)
    {
        float ex = x_des_ - x_body;
        float ey = y_des_ - y_body;
        float ex_dot = vx_d - vx_body;
        float ey_dot = vy_d - vy_body;
        float ex_2dot = ax_d - ax_body;
        float ey_2dot = ay_d - ay_body;

        integral1_x = std::clamp(integral1_x + ex*dt, -5.0f, 5.0f);
        integral1_y = std::clamp(integral1_y + ey*dt, -5.0f, 5.0f);

        s_x = ex_dot + lamda_ixy*ex + c*integral1_x;
        s_y = ey_dot + lamda_ixy*ey + c*integral1_y;

        float ux = (ex_2dot + lamda_ixy*ex_dot + c*ex + k_ixy*sat(s_x)) * m / fz;
        float uy = (ey_2dot + lamda_ixy*ey_dot + c*ey + k_ixy*sat(s_y)) * m / fz;

        roll_des = asin(sat(uy));
        pitch_des= asin(sat(-ux));

        roll_des = std::clamp(roll_des, (float)(-M_PI_8), (float)M_PI_8);
        pitch_des = std::clamp(pitch_des, (float)(-M_PI_8), (float)M_PI_8);

        RPY_to_Quaternion(roll_des, pitch_des, yaw_des);

        xd_pre = x_des_;
        yd_pre = y_des_;
        xd_dot_pre = xd_dot;
        yd_dot_pre = yd_dot;
    }
    void smc_xy(float x_des_, float y_des_, float vx_d, float vy_d, float ax_d, float ay_d)
    {
        float ex = x_des_ - x_body;
        float ey = y_des_ - y_body;
        float ex_dot = vx_d - vx_body;
        float ey_dot = vy_d - vy_body;
        float ex_2dot = ax_d - ax_body;
        float ey_2dot = ay_d - ay_body;

        s_x = ex_dot + lamda_xy * ex;
        s_y = ey_dot + lamda_xy * ey;

        float ux = (ex_2dot + lamda_xy * ex_dot + k_xy *sat(s_x/0.5f) + 0.0*vx_body) * m / fz;
        float uy = (ey_2dot + lamda_xy * ey_dot + k_xy *sat(s_y/0.5f) + 0.0*vy_body) * m / fz;

        roll_des = asin(sat(uy));
        pitch_des = asin(sat(-ux));

        roll_des = std::clamp(roll_des, (float)(-M_PI_10), (float)M_PI_10);
        pitch_des = std::clamp(pitch_des, (float)(-M_PI_10), (float)M_PI_10);

        RPY_to_Quaternion(roll_des, pitch_des, yaw_des);
    }
    void pid_xy(float x_des_, float y_des_)
    {
        float wn = 2.0;
        float shi = 0.85;
        float kp1 = 2*wn*shi;
        float kp2 = wn/(2*shi);
        // float ki1 = 0.0;
        float v_max = 1.5f;
        float vx_des_ = std::clamp(kp2*(x_des_ - x_body) , -v_max, v_max);
        float vy_des_ = std::clamp(kp2*(y_des_ - y_body) , -v_max, v_max);

        float ux = kp1 * (vx_des_ - vx_body)*m/(fz);
        float uy = kp1 * (vy_des_ - vy_body)*m/(fz);

        roll_des = asin(std::clamp(uy, -1.0f, 1.0f));
        pitch_des = asin(std::clamp(-ux, -1.0f, 1.0f));
        
        roll_des = std::clamp(roll_des, (float)(-M_PI_10), (float)M_PI_10);
        pitch_des = std::clamp(pitch_des, (float)(-M_PI_10), (float)M_PI_10);
        
        RPY_to_Quaternion(roll_des, pitch_des, yaw_des);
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
    void position()
    {
        this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 3); 
        RCLCPP_INFO(this->get_logger(), "position command sent");
    }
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
    void manual()
    {
        this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 1); 
        RCLCPP_INFO(this->get_logger(), "Manual command sent");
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
    rclcpp::TimerBase::SharedPtr timer1_;
    rclcpp::TimerBase::SharedPtr timer2_;
    
    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
    rclcpp::Publisher<VehicleAttitudeSetpoint>::SharedPtr vehicle_attitude_setpoint_publisher_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_publisher_;
    
    rclcpp::Subscription<VehicleLocalPosition>::SharedPtr vehicle_local_position_subscriber_;
    rclcpp::Subscription<VehicleAttitude>::SharedPtr vehicle_attitude_subscriber_;
    rclcpp::Subscription<InputRc>::SharedPtr input_rc_subscriber_;
    rclcpp::Subscription<VehicleStatus>::SharedPtr vehicle_status_subscriber_;
    rclcpp::Subscription<DistanceSensor>::SharedPtr distance_sensor_subscriber_;
    rclcpp::Subscription<BatteryStatus>::SharedPtr battery_status_subcriber_;
    rclcpp::Subscription<shape_info::msg::GimbalAttitude>::SharedPtr gimbal_attitude_subcriber_;
    rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr lp_info_subcriber_;

};

int main(int argc, char *argv[])
{
    std::cout << "Starting offboard control node..." << std::endl;
    rclcpp::init(argc, argv);
    
    csv_file << "time,x_des,y_des,x_body,y_body,vx_body,vy_body,ax_body,ay_body,"
            //  << "lp_valid,x_circle,y_circle,state[0],state[1],state[2],state[3],state[4],state[5],"
             << "x_p,y_p,vx_p,vy_p,ax_p,ay_p,"
             << "roll,pitch,yaw,roll_des,pitch_des,yaw_des,"
             << "fx,fy,fz,thrust_z,batt_remain,batt_volt,s_x,s_y,s_z,"
             << "mg,z_des,z_ds,vz,z_hat,dz_hat*m,dz_hat_dot,"
             << "vx_hat,dx_hat,dx_hat_dot,vy_hat,dy_hat,dy_hat_dot,"
             << "Fx_hat,Fx_drag"
             << "\n";

    // Create and spin the executor
    rclcpp::executors::MultiThreadedExecutor executor;
    auto node = std::make_shared<OffboardControl>();
    executor.add_node(node);

    executor.spin();  // Run the executor with multiple threads

    rclcpp::shutdown();
    return 0;
}