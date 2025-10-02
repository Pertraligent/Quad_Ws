// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from shape_info:msg/GimbalAttitude.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "shape_info/msg/gimbal_attitude.hpp"


#ifndef SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__BUILDER_HPP_
#define SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "shape_info/msg/detail/gimbal_attitude__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace shape_info
{

namespace msg
{

namespace builder
{

class Init_GimbalAttitude_yaw
{
public:
  explicit Init_GimbalAttitude_yaw(::shape_info::msg::GimbalAttitude & msg)
  : msg_(msg)
  {}
  ::shape_info::msg::GimbalAttitude yaw(::shape_info::msg::GimbalAttitude::_yaw_type arg)
  {
    msg_.yaw = std::move(arg);
    return std::move(msg_);
  }

private:
  ::shape_info::msg::GimbalAttitude msg_;
};

class Init_GimbalAttitude_pitch
{
public:
  explicit Init_GimbalAttitude_pitch(::shape_info::msg::GimbalAttitude & msg)
  : msg_(msg)
  {}
  Init_GimbalAttitude_yaw pitch(::shape_info::msg::GimbalAttitude::_pitch_type arg)
  {
    msg_.pitch = std::move(arg);
    return Init_GimbalAttitude_yaw(msg_);
  }

private:
  ::shape_info::msg::GimbalAttitude msg_;
};

class Init_GimbalAttitude_roll
{
public:
  Init_GimbalAttitude_roll()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_GimbalAttitude_pitch roll(::shape_info::msg::GimbalAttitude::_roll_type arg)
  {
    msg_.roll = std::move(arg);
    return Init_GimbalAttitude_pitch(msg_);
  }

private:
  ::shape_info::msg::GimbalAttitude msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::shape_info::msg::GimbalAttitude>()
{
  return shape_info::msg::builder::Init_GimbalAttitude_roll();
}

}  // namespace shape_info

#endif  // SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__BUILDER_HPP_
