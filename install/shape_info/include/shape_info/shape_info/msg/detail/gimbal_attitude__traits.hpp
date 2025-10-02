// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from shape_info:msg/GimbalAttitude.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "shape_info/msg/gimbal_attitude.hpp"


#ifndef SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__TRAITS_HPP_
#define SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "shape_info/msg/detail/gimbal_attitude__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace shape_info
{

namespace msg
{

inline void to_flow_style_yaml(
  const GimbalAttitude & msg,
  std::ostream & out)
{
  out << "{";
  // member: roll
  {
    out << "roll: ";
    rosidl_generator_traits::value_to_yaml(msg.roll, out);
    out << ", ";
  }

  // member: pitch
  {
    out << "pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.pitch, out);
    out << ", ";
  }

  // member: yaw
  {
    out << "yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const GimbalAttitude & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: roll
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "roll: ";
    rosidl_generator_traits::value_to_yaml(msg.roll, out);
    out << "\n";
  }

  // member: pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.pitch, out);
    out << "\n";
  }

  // member: yaw
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const GimbalAttitude & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace shape_info

namespace rosidl_generator_traits
{

[[deprecated("use shape_info::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const shape_info::msg::GimbalAttitude & msg,
  std::ostream & out, size_t indentation = 0)
{
  shape_info::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use shape_info::msg::to_yaml() instead")]]
inline std::string to_yaml(const shape_info::msg::GimbalAttitude & msg)
{
  return shape_info::msg::to_yaml(msg);
}

template<>
inline const char * data_type<shape_info::msg::GimbalAttitude>()
{
  return "shape_info::msg::GimbalAttitude";
}

template<>
inline const char * name<shape_info::msg::GimbalAttitude>()
{
  return "shape_info/msg/GimbalAttitude";
}

template<>
struct has_fixed_size<shape_info::msg::GimbalAttitude>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<shape_info::msg::GimbalAttitude>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<shape_info::msg::GimbalAttitude>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__TRAITS_HPP_
