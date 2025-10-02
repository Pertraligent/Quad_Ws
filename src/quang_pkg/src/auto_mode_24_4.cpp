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
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <shape_info/msg/shape_info.hpp>
#include <std_msgs/msg/string.hpp>

#include <eigen3/Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <stdint.h>

#include <chrono>
#include <iostream>
#include <cmath>

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace px4_msgs::msg;

//
#define M_PI 	3.14159265358979323846
#define M_PI_2 	1.57079632679489661923
#define M_PI_4 	0.78539816339744830962
#define M_PI_6 	0.52359877559829887308

float x = 0.0, y = 0.0, z = 0.0;
float vx = 0.0, vy = 0.0, vz = 0.0;

float z_des = -3.7, yaw_des = 0.0;
float x_body = 0.0, y_body = 0.0;

float thrust_z = 0.5, fz = 0.0;
float roll = 0.0, pitch = 0.0, yaw = 0.0;

//RC_inout
int rc_offboard_sw6 = 0; // rc_offboard = rc[5] kenh 6

// State machine / Mode
#define MANUAL_MODE 	0
#define OFFBOARD_MODE 	14
#define POSITION_MODE 	2
#define LANDING_MODE 	18
#define TAKEOFF_MODE 	17
constexpr unsigned int READY 	= 	0;
constexpr unsigned int MANUAL 	= 	1;
constexpr unsigned int ARM 		= 	2;
constexpr unsigned int TAKEOFF 	= 	3;
constexpr unsigned int LANDING 	= 	4;
constexpr unsigned int OFFBOARD = 	6;
constexpr unsigned int POSITION = 	7;
constexpr unsigned int STOP 	= 	100;
unsigned int STEP = READY;
bool armed_;
bool att_mode = true;
unsigned int nav_state_ = 99;

// PID
float integral1_x = 0.0, integral1_y = 0.0, integral1_z = 0.0;
float integral2_x = 0.0, integral2_y = 0.0, integral2_z = 0.0;
float dt = 0.02;
float quaternion[4];  
// system params
float g = 9.8;
float m = 1.545;
float b = 4.6 * pow(10,-6);
float omg_max = 1100;
float f_max = 4 * b * pow(omg_max,2); 

// shape info
int px, py, shape_id;
#define yellow_id 	1
#define red_id 		2
#define blue_id 	3

// kalman filter
float x_circle = 0.0, y_circle = 0.0;
float x_pre = 0.0, y_pre = 0.0, x_filtered = 0.0, y_filtered = 0.0, alpha = 0.8;

// trajectory
float x_target[5] = {7.5, 4.5, 4.5, -4.5, 0.0};
float y_target[5] = {0.0, 0.0, 0.0, 2.0, -4.0};
unsigned int target_index = 0;
float x_des_body = x_target[target_index];
float y_des_body = y_target[target_index];

unsigned int counter_timeout = 0;
unsigned int offboard_setpoint_counter_;

class OffboardControl : public rclcpp::Node
{
public:
	OffboardControl() : Node("offboard_control")
	{
		offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
		vehicle_attitude_setpoint_publisher_ = this->create_publisher<VehicleAttitudeSetpoint>("/fmu/in/vehicle_attitude_setpoint", 10);
		vehicle_command_publisher_ = this->create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
		trajectory_setpoint_publisher_ = this->create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
		custom_msg_publisher_= this->create_publisher<std_msgs::msg::String>("input_topic", 10);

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
		});
        vehicle_status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
            "/fmu/out/vehicle_status", qos, 	[this](const px4_msgs::msg::VehicleStatus::UniquePtr msg) {
				armed_ = msg->arming_state == 2;  // ARMED = 2
				nav_state_ = msg->nav_state;
			});
		vehicle_attitude_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleAttitude>(
		"/fmu/out/vehicle_attitude", qos,
		[this](const px4_msgs::msg::VehicleAttitude::UniquePtr msg) {

			double qw = msg->q[0];
            double qx = msg->q[1];
            double qy = msg->q[2];
            double qz = msg->q[3];

            roll = atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy)) ;
            pitch = asin(std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0));
            yaw = atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)) ;

		});

		input_rc_subscriber_ = this->create_subscription<px4_msgs::msg::InputRc>(
		"/fmu/out/input_rc", qos,
		[this](const px4_msgs::msg::InputRc::UniquePtr msg) {
			rc_offboard_sw6 = msg->values[5];

		});

		shape_info_subscriber_ = this->create_subscription<shape_info::msg::ShapeInfo>(
		"/shape_info", qos,
		[this](const shape_info::msg::ShapeInfo::UniquePtr msg) {
			px = msg->x;
			py = msg->y;
			shape_id = msg->shape_id;
		});

		offboard_setpoint_counter_ = 0;
		auto timer_callback = [this]() -> void {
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
						}
					break;

					case MANUAL:
						if(!armed_)
						{
							this->arm();
							offboard_setpoint_counter_ = 0;
							yaw_des = yaw;
						}
						else	
							if(offboard_setpoint_counter_ > 50) // delay 50x20ms = 1s 
							{
								STEP = ARM;
								// offboard_setpoint_counter_ = 0;
							}
					break;

					case ARM:
						if(nav_state_ != TAKEOFF_MODE)	
							this->takeoff();
						else
						{
							STEP = TAKEOFF;
							RCLCPP_INFO(this->get_logger(), "Takeoff Mode");
							// offboard_setpoint_counter_ = 0;
						}
					break;

					case TAKEOFF:
						if(z > -3.5)	offboard_setpoint_counter_ = 0;
						else 
							{
								RCLCPP_INFO(this->get_logger(), "Mode %d", nav_state_);
								publish_offboard_control_mode(!att_mode);
								if(offboard_setpoint_counter_ > 50) // delay 100x20ms = 2s 
								{
									STEP = OFFBOARD;
									offboard_setpoint_counter_ = 0;
								}
							}
					break;
					
					case OFFBOARD:
						if(nav_state_ != OFFBOARD_MODE)	
						{
							this->offboard();
							publish_offboard_control_mode(!att_mode);
							
							offboard_setpoint_counter_ = 0;
						}
						else 
						{
							if(shape_id == -1)
							{
								RCLCPP_INFO(this->get_logger(), "No shape detected");
								x_filtered = 0.0;
								y_filtered = 0.0;
							}
							else
							{
								x_circle = -1.0*z * tan(((float)px/300)*48*M_PI/180 - pitch);
								y_circle = -1.0*z * tan(((float)py/400)*64*M_PI/180 + roll);
								x_filtered = alpha * x_circle + (1 - alpha) * x_pre;
								y_filtered = alpha * y_circle + (1 - alpha) * y_pre;
								x_pre = x_filtered;
								y_pre = y_filtered;
							}
							switch (target_index)
							{
								case 0:
									handle_target(target_index, yellow_id, 700);
								break;

								case 1:
									handle_target(target_index, yellow_id, 500);
								break;

								case 2:
									handle_target(target_index, blue_id, 500);
								break;

								case 3:
									handle_target(target_index, red_id, 500);
								break;

								case 4:
									handle_target(target_index, red_id, 500);
								break;

								case 5:
									{
										publish_offboard_control_mode(!att_mode);
										x_des_body = 0.0;
										y_des_body = 0.0;
										Trajectory_setpoint(x_des_body, y_des_body);
										offboard_setpoint_counter_ = 0;
									}
									if(counter_timeout > 500) // delay 500x20ms = 10s 
									{
										offboard_setpoint_counter_ = 0;
										STEP = POSITION;
									}
									counter_timeout++;
								break;
							}
							counter_timeout++;
						}
					break;
					case POSITION:
						if(nav_state_ != POSITION_MODE)
							{
								this->position();
								offboard_setpoint_counter_ = 0;
							}
						else
						{
							if(offboard_setpoint_counter_ > 100)
								STEP = LANDING;
						}
					break;
					case LANDING:
						if(nav_state_ != LANDING_MODE)
						{
							this->landing();
						}	
						else
						{
							RCLCPP_INFO(this->get_logger(), "LANDING Mode");
							STEP = STOP;
						}
					break;
				}
			}
			else	this->position();
		};
	timer_ = this->create_wall_timer(20ms, timer_callback); // Interrupt every 20ms
	}

private:
	rclcpp::TimerBase::SharedPtr timer_;
	// Publisher
	rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
	rclcpp::Publisher<VehicleAttitudeSetpoint>::SharedPtr vehicle_attitude_setpoint_publisher_;
	rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_publisher_;
	rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr custom_msg_publisher_;
	// Subscriber
	rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_subscriber_;
	rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr vehicle_attitude_subscriber_;
	rclcpp::Subscription<px4_msgs::msg::InputRc>::SharedPtr input_rc_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
	rclcpp::Subscription<shape_info::msg::ShapeInfo>::SharedPtr shape_info_subscriber_;

	void manual();
	void position();	
	void offboard();
	void arm();
	void takeoff();
	void landing();
	void publish_vehicle_command(uint16_t command, float param1, float param2);

	float PID_inner(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral);
	float PID_outter(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral);
	void RPY_to_Quaternion(float Roll, float Pitch, float Yaw);
    void Controller_z(float DesiredValue);
    void Controller_xy(float DesiredValueX, float DesiredValueY);
	void publish_vehicle_attitude_setpoint();
	void Trajectory_setpoint(float x_des_body, float y_des_body);
	void publish_offboard_control_mode(bool mode);
	void servo(std::string data_input);
	void handle_target(unsigned int &target_index_, int color_id, unsigned int timeout);

};

void OffboardControl::handle_target(unsigned int &target_index_, int color_id, unsigned int timeout)
{
	if(shape_id == color_id && counter_timeout > 100)
	{
		publish_offboard_control_mode(att_mode);
		Controller_xy(x_filtered, y_filtered);
		Controller_z(z_des);
		publish_vehicle_attitude_setpoint();
		if(abs(x_filtered) > 0.2 || abs(y_filtered) > 0.2)
		{
			offboard_setpoint_counter_ = 0;
		}
		else
		{
			if(offboard_setpoint_counter_ > 50)
			{
				offboard_setpoint_counter_ = 0;
				servo(std::to_string(target_index_));
				target_index_ = target_index_ + 1;
				counter_timeout = 0;
				x_des_body = x_body + x_target[target_index_];
				y_des_body = y_body + y_target[target_index_];
			}
		}
	}
	else
	{
		publish_offboard_control_mode(!att_mode);
		Trajectory_setpoint(x_des_body, y_des_body);
		offboard_setpoint_counter_ = 0;
	}
	if(counter_timeout > timeout) // delay 50x20ms = 10s 
	{
		offboard_setpoint_counter_ = 0;
		servo(std::to_string(target_index_));
		target_index_ = target_index_ + 1;
		counter_timeout = 0;
		x_des_body = x_body + x_target[target_index_];
		y_des_body = y_body + y_target[target_index_];
	}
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

	RCLCPP_INFO(this->get_logger(), "offboard Attitude");
	
}
void OffboardControl::Trajectory_setpoint(float x_des_body_, float y_des_body_)
{
        TrajectorySetpoint msg{};
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
		float x_des_ = x_des_body_*cos(yaw_des) - y_des_body_*sin(yaw_des);
		float y_des_ = x_des_body_*sin(yaw_des) + y_des_body_*cos(yaw_des);
        msg.position = {x_des_, y_des_, z_des};
		msg.velocity = {NAN, NAN, NAN};
		msg.yaw = yaw_des;
        trajectory_setpoint_publisher_->publish(msg);
}
float OffboardControl::PID_inner(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral)
{
    float err = DesiredValue - CurrentValue;
    float PID = Kp * err + ki * integral;
    integral += err * dt;
    integral = std::clamp(integral, -1.0f, 1.0f);
    return PID;
}

float OffboardControl::PID_outter(float DesiredValue, float CurrentValue, float Kp, float ki, float &integral)
{
    float err = DesiredValue - CurrentValue;
    float PID = Kp * err + ki * integral;
    integral += err * dt;
    integral = std::clamp(integral, -1.0f, 1.0f);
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
		PID_outter(DesiredValue, z, kp2, ki, integral2_z),
		vz, kp1, ki, integral1_z);
	
    fz = ((g - PID) * m) / (cos(roll) * cos(pitch));
    float thrust = -fz/f_max;
	thrust_z = std::clamp(thrust, 0.3f, 0.8f);
}
void OffboardControl::Controller_xy(float x_filtered_, float y_filtered_)
{
    float Yaw_d = yaw_des - M_PI/2;

    float wn = 1.35;
    float shi = 0.85;
    float kp1 = 2*wn*shi;
    float kp2 = wn/(2*shi);
    float ki1 = 0.04;
    float ki2 = 0.04;
	float x_des_body_ = 0.2;
	float y_des_body_ = 0.0;

	float x_des_ned_ = x_des_body_*cos(yaw_des) - y_des_body_*sin(yaw_des);
	float y_des_ned_ = x_des_body_*sin(yaw_des) + y_des_body_*cos(yaw_des);

    float x_ned_ = x_filtered_*cos(yaw_des) - y_filtered_*sin(yaw_des);		
	float y_ned_ = x_filtered_*sin(yaw_des) + y_filtered_*cos(yaw_des);		

    float ux1 = PID_inner(PID_outter(x_des_ned_, x_ned_, kp2, ki2, integral2_x), vx, kp1, ki1, integral1_x);
    float uy1 = PID_inner(PID_outter(y_des_ned_, y_ned_, kp2, ki2, integral2_y), vy, kp1, ki1, integral1_y);

    float ux = -(ux1 * m) / fz;
    float uy = -(uy1 * m) / fz;

	float Roll_d = asin(std::clamp(ux * sin(Yaw_d) - uy * cos(Yaw_d), -1.0, 1.0));
	float Pitch_d = asin(std::clamp((ux * cos(Yaw_d) + uy * sin(Yaw_d)) / cos(Roll_d), -1.0, 1.0));

	Roll_d = std::clamp(Roll_d, (float)(-M_PI_6), (float)M_PI_6);
	Pitch_d = std::clamp(Pitch_d, (float)(-M_PI_6), (float)M_PI_6);

    RPY_to_Quaternion(Pitch_d, -Roll_d, Yaw_d + M_PI/2);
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
void OffboardControl::manual()
{
	this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 1); 
	RCLCPP_INFO(this->get_logger(), "Manual command sent");
}
void OffboardControl::position()
{
	this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 3); 
	RCLCPP_INFO(this->get_logger(), "position command sent");
}
void OffboardControl::offboard()
{
	this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6); 
	RCLCPP_INFO(this->get_logger(), "Offboard command sent");
}

void OffboardControl::arm()
{
    publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0);
    RCLCPP_INFO(this->get_logger(), "Arm command sent");
}

void OffboardControl::takeoff()
{
	auto msg = px4_msgs::msg::VehicleCommand();
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    msg.param1 = 0.0f;         // pitch
    msg.param2 = 0.0f;
    msg.param3 = 0.0f;
    msg.param4 = 0.0f;         // yaw angle
    msg.param5 = NAN;          // latitude
    msg.param6 = NAN;          // longitude
    msg.param7 = NAN;        // altitude

    msg.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_TAKEOFF;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;

    RCLCPP_INFO(this->get_logger(), "Sending TAKEOFF command");
    vehicle_command_publisher_->publish(msg);
}

void OffboardControl::landing()
{          
    px4_msgs::msg::VehicleCommand msg{};
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    msg.command = 21;  // MAV_CMD_NAV_LAND
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
	msg.param1 = NAN;         // pitch
    msg.param2 = NAN;
    msg.param3 = NAN;
    msg.param4 = NAN;         // yaw angle
    msg.param5 = NAN;          // latitude
    msg.param6 = NAN;          // longitude
    vehicle_command_publisher_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Sent LAND command");
}

void OffboardControl::publish_offboard_control_mode(bool mode)
{
    OffboardControlMode msg{};
    msg.position = !mode;
    msg.velocity = false;
    msg.acceleration = false;
    msg.attitude = mode;
    msg.direct_actuator = false;
	msg.thrust_and_torque = false;
    msg.body_rate = false;
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    offboard_control_mode_publisher_->publish(msg);
}

void OffboardControl::publish_vehicle_command(uint16_t command, float param1, float param2)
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

int main(int argc, char *argv[])
{
	std::cout << "Starting offboard control node..." << std::endl;
	setvbuf(stdout, NULL, _IONBF, BUFSIZ);
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<OffboardControl>());

	rclcpp::shutdown();
	return 0;
}


// ros2 run camera_ros camera_node 
// ros2 run my_shape_detector shape_detection

// ./run_nodes.sh
// tmux kill-server
// ./scripts/start_micro_ros_agent.sh 
// ros2 run test_serial test_serial_node 
// ros2 run quang_pkg auto_mode 

// source install/setup.bash