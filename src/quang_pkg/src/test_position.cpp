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


float x_des = 0.0, y_des = 0.0, z_des = 0.0;

size_t current_waypoint_index = 0;
float x_0, y_0, z_0;

float x = 0.0, y = 0.0, z = 0.0, z_optical = 0.0;
float vx = 0.0, vy = 0.0, vz = 0.0;
float vx_optical = 0.0, vy_optical = 0.0;
float x_circle = 0.0, y_circle = 0.0;
float vx_des = 0.0, vy_des = 0.0, vz_des = 0.0;
float vx_des_body = 0.0, vy_des_body = 0.0, vz_des_body = 0.0;
float x_des_body = 0.0, y_des_body = 0.0;
float roll = 0.0, pitch = 0.0, yaw = 0.0;
float thrust_des = 0.5, fz = 0.0;
float roll_des = 0.0, pitch_des = 0.0, yaw_des = (0*M_PI/180)-M_PI/2;
bool local_position_low_flag;

int px, py, shape_id;
float x_pre = 0.0, y_pre = 0.0, x_filtered = 0.0, y_filtered = 0.0, alpha = 0.5;

//RC_inout
int rc_offboard_sw8 = 0, rc_flight_mode_sw5 = 0, rc_auto_sw6 = 0; // rc_offboard = rc[5] kenh 6

constexpr unsigned int READY = 0, MANUAL = 1, ARM = 2, TAKEOFF = 3, LANDING = 4, LOITER = 5, OFFBOARD = 6, POSITION = 7, STOP = 100;
unsigned int STEP = READY;

class OffboardControl : public rclcpp::Node
{
public:
	OffboardControl() : Node("offboard_control")
	{
		offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
		vehicle_attitude_setpoint_publisher_ = this->create_publisher<VehicleAttitudeSetpoint>("/fmu/in/vehicle_attitude_setpoint", 10);
		vehicle_command_publisher_ = this->create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
		trajectory_setpoint_publisher_ = this->create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);

		rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 10), qos_profile);

		vehicle_local_position_subscriber_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
		"/fmu/out/vehicle_local_position", qos,
		[this](const px4_msgs::msg::VehicleLocalPosition::UniquePtr msg) {
			x = msg->x; y = msg->y; 
            z = msg->z;
			vx = msg->vx; vy = msg->vy; vz = msg->vz;
		});

		shape_info_subscriber_ = this->create_subscription<shape_info::msg::ShapeInfo>(
		"/shape_info", qos,
		[this](const shape_info::msg::ShapeInfo::UniquePtr msg) {
			px = msg->x;
			py = msg->y;
			shape_id = msg->shape_id;
		});

		
		vehicle_optical_flow_vel_subscription_ = this->create_subscription<px4_msgs::msg::VehicleOpticalFlowVel>(
			"/fmu/out/vehicle_optical_flow_vel", qos,
			[this](const px4_msgs::msg::VehicleOpticalFlowVel::UniquePtr msg) {
				vx_optical = msg->vel_ne[0];
				vy_optical = msg->vel_ne[1];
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

		input_rc_subscriber_ = this->create_subscription<px4_msgs::msg::InputRc>(
		"/fmu/out/input_rc", qos,
		[this](const px4_msgs::msg::InputRc::UniquePtr msg) {
			rc_offboard_sw8 = msg->values[7];
			rc_flight_mode_sw5 = msg->values[4];
			rc_auto_sw6 = msg->values[5];

		});

        distance_sub_ = this->create_subscription<px4_msgs::msg::DistanceSensor>(
            "/fmu/out/distance_sensor", qos,
            [this](const px4_msgs::msg::DistanceSensor::UniquePtr msg) {
                z_optical = -(msg->current_distance);
            });

		failsafe_flags_subscriber_ = this->create_subscription<px4_msgs::msg::FailsafeFlags>(
			"/fmu/out/failsafe_flags", qos,
			[this](const px4_msgs::msg::FailsafeFlags::UniquePtr msg) {
				if (msg->local_position_accuracy_low)
				{
					RCLCPP_WARN(this->get_logger(), "Local position accuracy is low. Switching to ATTITUDE mode.");
					local_position_low_flag = true;
				}		
			});

			offboard_setpoint_counter_ = 0;
			std::ofstream file_init("data_log.csv", std::ios::out | std::ios::app);
			file_init << "shape_id, px, py, z, x_circle, x_filtered, y_circle, y_filtered" << std::endl;
			file_init.close();

			auto timer_callback = [this]() -> void {
				if(px != 0 && py != 0)
				{
					x_circle = -1.0*z * tan(((float)px/240)*48*M_PI/180 - pitch);
					y_circle = -1.0*z * tan(((float)py/320)*64*M_PI/180 + roll);

					x_filtered = alpha * x_circle + (1 - alpha) * x_pre;
					y_filtered = alpha * y_circle + (1 - alpha) * y_pre;

					x_pre = x_filtered;
					y_pre = y_filtered;

					RCLCPP_INFO(this->get_logger(), "shape_id = %d, px = %d, py = %d", shape_id, px, py);
					RCLCPP_INFO(this->get_logger(), "x_circle = %.3f, y_circle = %.3f", x_circle, y_circle);
					RCLCPP_INFO(this->get_logger(), "x_filtered = %.3f, y_filtered = %.3f", x_filtered, y_filtered);
				}
				else
				{
					RCLCPP_INFO(this->get_logger(), "No shape detected");
					x_filtered = 0.0;
					y_filtered = 0.0;
				}
					

				if(rc_auto_sw6 < 1500)
				{
					std::ofstream file("data_log.csv", std::ios::out | std::ios::app);
					file << shape_id << "," << px << "," << py << "," << z << "," << x_circle  << "," << x_filtered  << "," << y_circle  << "," << y_filtered << "\n";
					file.close();
				}	
			};
		timer_ = this->create_wall_timer(20ms, timer_callback);
	}
	void arm();
	void manual();
	void position();
	void loiter();
	void offboard();
	void takeoff();
    void landing();
	std::array<float,2> pid_z_controller();
	std::array<float,2> Controller_xy();
	float pid_x_controller();
	void Trajectory_setpoint();

private:
	rclcpp::TimerBase::SharedPtr timer_;

	rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
	rclcpp::Publisher<VehicleAttitudeSetpoint>::SharedPtr vehicle_attitude_setpoint_publisher_;
	rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_publisher_;
	rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_subscriber_;
	rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr vehicle_attitude_subscriber_;
	rclcpp::Subscription<px4_msgs::msg::InputRc>::SharedPtr input_rc_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::DistanceSensor>::SharedPtr distance_sub_;
	rclcpp::Subscription<shape_info::msg::ShapeInfo>::SharedPtr shape_info_subscriber_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOpticalFlowVel>::SharedPtr vehicle_optical_flow_vel_subscription_;
	rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;

	// rclcpp::Subscription<my_msg::msg::FuzzyAvoid>::SharedPtr fuzzy_avoid_sub_;
	// rclcpp::Subscription<my_msg::msg::Data>::SharedPtr distance_sub_;
	rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr failsafe_flags_subscriber_;

	std::atomic<uint64_t> timestamp_;
	unsigned int offboard_setpoint_counter_;
    bool armed_;
    int nav_state_ = 99;
	void publish_offboard_control_mode();
	void publish_attitude_setpoint();
	void publish_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);
};
void OffboardControl::Trajectory_setpoint()
{
        TrajectorySetpoint msg{};
    
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
		float x_des = x_des_body*cos(yaw_des)- y_des_body*sin(yaw_des);
		float y_des = x_des_body*sin(yaw_des)+ y_des_body*cos(yaw_des);
        msg.position = {x_des, y_des, -2.0};
		// float vx_des = vx_des_body*cos(yaw)- vy_des_body*sin(yaw);
		// float vy_des = vx_des_body*sin(yaw)+ vy_des_body*cos(yaw);
		msg.velocity = {NAN, NAN, NAN};
		msg.yaw = yaw_des;
        trajectory_setpoint_publisher_->publish(msg);
    
        RCLCPP_INFO(this->get_logger(), "offboard velocity");
}
std::array<float,2> OffboardControl::pid_z_controller()
{
	float g = 9.80665, m = 1.535, b = 1.5e-4;
	float wmax = 189;
	float Kp1 = 2*0.8*2.3;
	float Kp2 = 2.3/(2*0.8);
	float error = std::clamp(z_des - z, -0.5f, 0.5f);
	float uz = Kp1*(Kp2*error - vz);
	float fz = (g - uz)*m/(cos(roll)*cos(pitch));
	float fz_max = 4*b*wmax*wmax;
	return {std::clamp(-fz/fz_max, -1.0f, 0.0f), fz};
}
std::array<float,2> OffboardControl::Controller_xy()
{
    float ux = 0.0;
    float uy = 0.0;
    float ux1 = 0.0;
    float uy1 = 0.0;
    float Roll_d = 0.0;
    float Pitch_d = 0.0;
    float m = 1.535;
	float Kp1 = 0.35;

    ux1 = Kp1*(vx_des - vx_optical);
    uy1 = Kp1*(vy_des - vy_optical);
    
    ux = -(ux1 * m) / fz;
    uy = -(uy1 * m) / fz;

    if((ux * sin(yaw_des) - uy * cos(yaw_des)) >= 1)         Roll_d = M_PI/2;
    else if((ux * sin(yaw_des) - uy * cos(yaw_des)) <= -1)   Roll_d = -M_PI/2;
    else                                                 	 Roll_d = asin(ux * sin(yaw_des) - uy * cos(yaw_des));
    
    if(((ux * cos(yaw_des) + uy * sin(yaw_des)) / cos(Roll_d)) >= 1)         Pitch_d = M_PI/2;
    else if(((ux * cos(yaw_des) + uy * sin(yaw_des)) / cos(Roll_d)) <= -1)   Pitch_d = -M_PI/2;
    else                                                                 	 Pitch_d = asin((ux * cos(yaw_des) + uy * sin(yaw_des)) / cos(Roll_d));

    if(Roll_d < -M_PI/6)     Roll_d = -M_PI/6;
    else if(Roll_d > M_PI/6) Roll_d = M_PI/6;

    if(Pitch_d < -M_PI/6)     Pitch_d = -M_PI/6;
    else if(Pitch_d > M_PI/6) Pitch_d = M_PI/6;

	return {Roll_d, Pitch_d};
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
void OffboardControl::loiter()
{
	this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 4); 
	RCLCPP_INFO(this->get_logger(), "hold (loiter) command sent");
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
    msg.param7 = -3.0f;        // altitude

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
void OffboardControl::publish_offboard_control_mode()
{
	OffboardControlMode msg{};
	msg.position = true;
	msg.velocity = false;
	msg.acceleration = false;
	msg.attitude = false;
	msg.direct_actuator = false;
	msg.thrust_and_torque = false;
	msg.body_rate = false;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	offboard_control_mode_publisher_->publish(msg);
}

void OffboardControl::publish_attitude_setpoint()
{
	VehicleAttitudeSetpoint msg{};
	Eigen::AngleAxisd rollAngle(pitch_des, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd pitchAngle(-roll_des, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd yawAngle(yaw_des + M_PI/2, Eigen::Vector3d::UnitZ());
	    // Eigen::AngleAxisd yawAngle(yaw_des, Eigen::Vector3d::UnitZ());

    Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;
	msg.q_d = {static_cast<float>(q.w()), 
				static_cast<float>(q.x()), 
				static_cast<float>(q.y()), 
				static_cast<float>(q.z())};
	msg.thrust_body = {0.0, 0.0, thrust_des};
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	vehicle_attitude_setpoint_publisher_->publish(msg);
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
// sudo MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600
//colcon build --packages-select quang_pkg
//source install/setup.bash 
// ros2 run quang_pkg test_position