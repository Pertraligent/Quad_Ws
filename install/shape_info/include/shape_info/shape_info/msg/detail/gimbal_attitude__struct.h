// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from shape_info:msg/GimbalAttitude.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "shape_info/msg/gimbal_attitude.h"


#ifndef SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__STRUCT_H_
#define SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Struct defined in msg/GimbalAttitude in the package shape_info.
typedef struct shape_info__msg__GimbalAttitude
{
  float roll;
  float pitch;
  float yaw;
} shape_info__msg__GimbalAttitude;

// Struct for a sequence of shape_info__msg__GimbalAttitude.
typedef struct shape_info__msg__GimbalAttitude__Sequence
{
  shape_info__msg__GimbalAttitude * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} shape_info__msg__GimbalAttitude__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__STRUCT_H_
