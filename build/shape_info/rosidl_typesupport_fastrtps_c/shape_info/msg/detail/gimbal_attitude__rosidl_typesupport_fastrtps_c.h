// generated from rosidl_typesupport_fastrtps_c/resource/idl__rosidl_typesupport_fastrtps_c.h.em
// with input from shape_info:msg/GimbalAttitude.idl
// generated code does not contain a copyright notice
#ifndef SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
#define SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_


#include <stddef.h>
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "shape_info/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "shape_info/msg/detail/gimbal_attitude__struct.h"
#include "fastcdr/Cdr.h"

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_shape_info
bool cdr_serialize_shape_info__msg__GimbalAttitude(
  const shape_info__msg__GimbalAttitude * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_shape_info
bool cdr_deserialize_shape_info__msg__GimbalAttitude(
  eprosima::fastcdr::Cdr &,
  shape_info__msg__GimbalAttitude * ros_message);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_shape_info
size_t get_serialized_size_shape_info__msg__GimbalAttitude(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_shape_info
size_t max_serialized_size_shape_info__msg__GimbalAttitude(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_shape_info
bool cdr_serialize_key_shape_info__msg__GimbalAttitude(
  const shape_info__msg__GimbalAttitude * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_shape_info
size_t get_serialized_size_key_shape_info__msg__GimbalAttitude(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_shape_info
size_t max_serialized_size_key_shape_info__msg__GimbalAttitude(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_shape_info
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, shape_info, msg, GimbalAttitude)();

#ifdef __cplusplus
}
#endif

#endif  // SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
