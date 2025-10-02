// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from shape_info:msg/GimbalAttitude.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "shape_info/msg/detail/gimbal_attitude__functions.h"
#include "shape_info/msg/detail/gimbal_attitude__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace shape_info
{

namespace msg
{

namespace rosidl_typesupport_introspection_cpp
{

void GimbalAttitude_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) shape_info::msg::GimbalAttitude(_init);
}

void GimbalAttitude_fini_function(void * message_memory)
{
  auto typed_message = static_cast<shape_info::msg::GimbalAttitude *>(message_memory);
  typed_message->~GimbalAttitude();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember GimbalAttitude_message_member_array[3] = {
  {
    "roll",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(shape_info::msg::GimbalAttitude, roll),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "pitch",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(shape_info::msg::GimbalAttitude, pitch),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "yaw",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(shape_info::msg::GimbalAttitude, yaw),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers GimbalAttitude_message_members = {
  "shape_info::msg",  // message namespace
  "GimbalAttitude",  // message name
  3,  // number of fields
  sizeof(shape_info::msg::GimbalAttitude),
  false,  // has_any_key_member_
  GimbalAttitude_message_member_array,  // message members
  GimbalAttitude_init_function,  // function to initialize message memory (memory has to be allocated)
  GimbalAttitude_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t GimbalAttitude_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &GimbalAttitude_message_members,
  get_message_typesupport_handle_function,
  &shape_info__msg__GimbalAttitude__get_type_hash,
  &shape_info__msg__GimbalAttitude__get_type_description,
  &shape_info__msg__GimbalAttitude__get_type_description_sources,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace msg

}  // namespace shape_info


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<shape_info::msg::GimbalAttitude>()
{
  return &::shape_info::msg::rosidl_typesupport_introspection_cpp::GimbalAttitude_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, shape_info, msg, GimbalAttitude)() {
  return &::shape_info::msg::rosidl_typesupport_introspection_cpp::GimbalAttitude_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif
