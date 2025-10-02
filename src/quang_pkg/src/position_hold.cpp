#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/input_rc.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/distance_sensor.hpp>
#include <px4_msgs/msg/vehicle_optical_flow_vel.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <shape_info/msg/shape_info.hpp>
#include <shape_info/msg/gimbal_attitude.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int8.hpp>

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
#define M_PI_8 0.39269908169872415481
#define M_PI_15 0.20943951023931953532
#define M_PI_25 0.12566370614359174312

float x = 0.0, y = 0.0, z = 0.0;
float z_ds = 0.0;
float x_body = 0.0, y_body = 0.0;
float vx = 0.0, vy = 0.0, vz = 0.0;
float v_max_xy = 2.0; // Maximum velocity in XY plane
float vx_body = 0.0, vy_body = 0.0;
float x_des = 0.0, y_des = 0.0, z_des = 0.0;
float x_circle = 0.0, y_circle = 0.0;
float vx_des = 0.0, vy_des = 0.0, vz_des = 0.0;
float vx_des_body = 0.0, vy_des_body = 0.0, vz_des_body = 0.0;
float x_des_body = 0.0, y_des_body = 0.0;
float roll = 0.0, pitch = 0.0, yaw = 0.0;

float roll_des = 0.0, pitch_des = 0.0, yaw_des = 0.0;

int px, py, shape_id;
#define yellow_id   1
#define red_id      2
#define blue_id     3
#define heliport_id 4

float roll_gimbal, pitch_gimbal, yaw_gimbal;
float x_pre = 0.0, y_pre = 0.0, x_filtered = 0.0, y_filtered = 0.0, alpha = 0.8;

int rc_offboard_sw8 = 0, rc_flight_mode_sw5 = 0, rc_auto_sw6 = 0;

unsigned int offboard_setpoint_counter_;
// PID
float integral1_x = 0.0, integral1_y = 0.0, integral1_z = 0.0;
float integral2_x = 0.0, integral2_y = 0.0, integral2_z = 0.0;
float quaternion[4];  
// system params
float g = 9.8;
float m = 1.545;
float b = 4.6 * pow(10,-6);
float omg_max = 1100;
float f_max = 4 * b * pow(omg_max,2); 
float thrust_z = 0.5, fz = 0.0;

// PID
float integral1 = 0.0;
float integral2 = 0.0;
float dt = 0.02;
class OffboardControl : public rclcpp::Node
{
public:
	OffboardControl() : Node("offboard_control")
	{
		offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
		vehicle_attitude_setpoint_publisher_ = this->create_publisher<VehicleAttitudeSetpoint>("/fmu/in/vehicle_attitude_setpoint", 10);
		vehicle_command_publisher_ = this->create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
        custom_msg_publisher_= this->create_publisher<std_msgs::msg::String>("input_topic", 10);
        shape_id_publisher_ = this->create_publisher<std_msgs::msg::Int8>("/request_shape_id", 10);

		rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 10), qos_profile);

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
            roll_gimbal = msg->roll;
            pitch_gimbal = msg->pitch;
            yaw_gimbal = msg->yaw;
            // RCLCPP_INFO(this->get_logger(), "roll_gimbal = %.3f, pitch_gimbal = %.3f", roll_gimbal, pitch_gimbal);
        });

		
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

        distance_sensor_subscriber_ = this->create_subscription<px4_msgs::msg::DistanceSensor>(
        "/fmu/out/distance_sensor", qos,
        [this](const px4_msgs::msg::DistanceSensor::UniquePtr msg) {
            z_ds = msg->current_distance;
            z_ds = -z_ds/(cos(roll)*cos(pitch));
        });

		input_rc_subscriber_ = this->create_subscription<px4_msgs::msg::InputRc>(
		"/fmu/out/input_rc", qos,
		[this](const px4_msgs::msg::InputRc::UniquePtr msg) {
			rc_offboard_sw8 = msg->values[7];
			rc_flight_mode_sw5 = msg->values[4];
			rc_auto_sw6 = msg->values[5];

		});

        offboard_setpoint_counter_ = 0;

        auto timer_callback = [this]() -> void {
            request_shape_id(int8_t(heliport_id));

            if(shape_id == heliport_id)
            {
                // x_circle = -1.0*z * tan(((float)px/300)*48*M_PI/180 - pitch);
                // y_circle = -1.0*z * tan(((float)py/400)*64*M_PI/180 + roll);

                x_circle = -z_ds * tan(((float)px/240)*48*M_PI/180 - pitch_gimbal*M_PI/180);
                y_circle = -z_ds * tan(((float)py/320)*64*M_PI/180 - roll_gimbal*M_PI/180);
                x_filtered = alpha * x_circle + (1 - alpha) * x_pre;
                y_filtered = alpha * y_circle + (1 - alpha) * y_pre;
                x_pre = x_filtered;
                y_pre = y_filtered;

                RCLCPP_INFO(this->get_logger(), "shape_id = %d, px = %d, py = %d", shape_id, px, py);
                RCLCPP_INFO(this->get_logger(), "z_ds = %.3f, x_filtered = %.3f, y_filtered = %.3f", z_ds, x_filtered, y_filtered);

                if(abs(x_filtered) > 0.12 || abs(y_filtered) > 0.12)
                {
                    offboard_setpoint_counter_ = 0;
                }
                else
                {
                    if(offboard_setpoint_counter_ > 50)
                        servo("2");
                }
            }
            else
            {
                RCLCPP_INFO(this->get_logger(), "No shape detected");
                RCLCPP_INFO(this->get_logger(), "z_ds = %.3f", z_ds);
                x_filtered = 0.0;
                y_filtered = 0.0;
            }

            publish_offboard_control_mode();  
            if(rc_auto_sw6 > 1500)
            {
                Controller_z(z_des);
                Controller_xy(x_filtered, y_filtered);
                publish_vehicle_attitude_setpoint();
                
            }	
            else
            {
                yaw_des = yaw; 
                z_des = z_ds;
                integral1 = 0.0;
                integral2 = 0.0;
            }
            offboard_setpoint_counter_++;
        };
    timer_ = this->create_wall_timer(20ms, timer_callback);

    }
private:
	rclcpp::TimerBase::SharedPtr timer_;

	rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
	rclcpp::Publisher<VehicleAttitudeSetpoint>::SharedPtr vehicle_attitude_setpoint_publisher_;
	rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr custom_msg_publisher_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr shape_id_publisher_;

	rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_subscriber_;
	rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr vehicle_attitude_subscriber_;
	rclcpp::Subscription<px4_msgs::msg::InputRc>::SharedPtr input_rc_subscriber_;
	rclcpp::Subscription<shape_info::msg::ShapeInfo>::SharedPtr shape_info_subscriber_;
    rclcpp::Subscription<shape_info::msg::GimbalAttitude>::SharedPtr gimbal_attitude_subcriber_;
    rclcpp::Subscription<px4_msgs::msg::DistanceSensor>::SharedPtr distance_sensor_subscriber_;    

	void publish_vehicle_attitude_setpoint();
    float PID_inner(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral);
    float PID_outter(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral);
    void Controller_z(float DesiredValue);
    void Controller_xy(float x_filtered_, float y_filtered_);
    void RPY_to_Quaternion(float Roll, float Pitch, float Yaw);
    void publish_offboard_control_mode();
    void servo(std::string data_input);
    void request_shape_id(std::int8_t id);
    
        
};
void OffboardControl::request_shape_id(std::int8_t id)
{
    std_msgs::msg::Int8 msg;
    msg.data = id;
    shape_id_publisher_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "request_shape_id = %d", id);
}
void OffboardControl::servo(std::string data_input)
{
    std_msgs::msg::String msg;
    msg.data = data_input;
    custom_msg_publisher_->publish(msg);
}
void OffboardControl::publish_vehicle_attitude_setpoint()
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

float OffboardControl::PID_inner(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral)
{
    float err = DesiredValue - CurrentValue;
    float PID = Kp * err + ki * integral;
    integral += err * dt;
    integral = std::clamp(integral, -2.0f, 2.0f);
    return PID;
}

float OffboardControl::PID_outter(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral)
{
    float err = DesiredValue - CurrentValue;
    float PID = Kp * err + ki * integral;
    integral += err * dt;
    integral = std::clamp(integral, -2.0f, 2.0f);
    return std::clamp(PID, -2.0f, 2.0f);
}
void OffboardControl::Controller_z(float DesiredValue)
{
    float wn = 3.5;
    float shi = 0.8;
    float kp1 = 2*wn*shi;
    float kp2 = wn/(2*shi);
	float ki = 0.0f;

	float PID = PID_inner(
		PID_outter(DesiredValue, z_ds, kp2, ki, integral2_z),
		vz, kp1, ki, integral1_z);
	
    fz = ((g - PID) * m) / (cos(roll) * cos(pitch));
    float thrust = -fz/f_max;
	thrust_z = std::clamp(thrust, -0.8f, -0.3f);
}
void OffboardControl::Controller_xy(float x_filtered_, float y_filtered_)
{
    float wn = 1.0;
    float shi = 0.85;
    float kp1 = 2*wn*shi;
    float kp2 = wn/(2*shi);
    float ki1 = 0.1f;
    float ki2 = 0.1f;
	float x_des_body_ = 0.0;
	float y_des_body_ = 0.0;

    float vx_des_ = PID_outter(x_des_body_, x_filtered_, kp2, ki2, integral2_x);
    float vy_des_ = PID_outter(y_des_body_, y_filtered_, kp2, ki2, integral2_y);
    float v_norm_ = sqrt(vx_des_ * vx_des_ + vy_des_ * vy_des_);

    if(v_norm_ > v_max_xy)
    {
        vx_des_ = (vx_des_ / v_norm_) * v_max_xy;
        vy_des_ = (vy_des_ / v_norm_) * v_max_xy;
    }


    float ux1 = PID_inner(vx_des_, vx_body, kp1, ki1, integral1_x);
    float uy1 = PID_inner(vy_des_, vy_body, kp1, ki1, integral1_y);

    float ux = -(ux1 * m) / fz;
    float uy = -(uy1 * m) / fz;

	float Roll_d = asin(std::clamp(-uy, -1.0f, 1.0f));
	float Pitch_d = asin(std::clamp(ux, -1.0f, 1.0f));

	Roll_d = std::clamp(Roll_d, (float)(-M_PI_25), (float)M_PI_25);
	Pitch_d = std::clamp(Pitch_d, (float)(-M_PI_25), (float)M_PI_25);

    RPY_to_Quaternion(Roll_d, Pitch_d, yaw_des);
}

void OffboardControl::publish_offboard_control_mode()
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
                
void OffboardControl::RPY_to_Quaternion(float Roll, float Pitch, float Yaw)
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

int main(int argc, char *argv[])
{
    std::cout << "Starting offboard control node..." << std::endl;
    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OffboardControl>());

    rclcpp::shutdown();
    return 0;
}


// ./run_nodes.sh
// tmux kill-server
// ros2 run test_serial test_serial_node 
// ros2 run quang_pkg auto_mode 
// cd src/quang_pkg/quang_pkg
// ros2 run quang_pkg position_hold
// source install/setup.bash





// libcamera-vid -n -t 0 --width 1640 --height 1232 --framerate 30 --codec mjpeg -o udp://127.0.0.1:5000
// ./scripts/start_micro_ros_agent.sh 
// ros2 run quang_pkg position_hold

// python3 picamera_v2.py
// python3 read_gimbal.py