// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from shape_info:msg/GimbalAttitude.idl
// generated code does not contain a copyright notice

#include "shape_info/msg/detail/gimbal_attitude__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_shape_info
const rosidl_type_hash_t *
shape_info__msg__GimbalAttitude__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x3e, 0xd9, 0x55, 0x39, 0x12, 0x3f, 0x0b, 0x54,
      0xc5, 0xf3, 0x8c, 0x58, 0x98, 0x5f, 0xd8, 0xa7,
      0x0b, 0xff, 0xc5, 0x52, 0x5f, 0x83, 0x24, 0xb8,
      0x0b, 0x5a, 0x3a, 0x50, 0x5b, 0x91, 0x92, 0xc2,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types

// Hashes for external referenced types
#ifndef NDEBUG
#endif

static char shape_info__msg__GimbalAttitude__TYPE_NAME[] = "shape_info/msg/GimbalAttitude";

// Define type names, field names, and default values
static char shape_info__msg__GimbalAttitude__FIELD_NAME__roll[] = "roll";
static char shape_info__msg__GimbalAttitude__FIELD_NAME__pitch[] = "pitch";
static char shape_info__msg__GimbalAttitude__FIELD_NAME__yaw[] = "yaw";

static rosidl_runtime_c__type_description__Field shape_info__msg__GimbalAttitude__FIELDS[] = {
  {
    {shape_info__msg__GimbalAttitude__FIELD_NAME__roll, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {shape_info__msg__GimbalAttitude__FIELD_NAME__pitch, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {shape_info__msg__GimbalAttitude__FIELD_NAME__yaw, 3, 3},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
shape_info__msg__GimbalAttitude__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {shape_info__msg__GimbalAttitude__TYPE_NAME, 29, 29},
      {shape_info__msg__GimbalAttitude__FIELDS, 3, 3},
    },
    {NULL, 0, 0},
  };
  if (!constructed) {
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "float32 roll\n"
  "float32 pitch\n"
  "float32 yaw";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
shape_info__msg__GimbalAttitude__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {shape_info__msg__GimbalAttitude__TYPE_NAME, 29, 29},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 39, 39},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
shape_info__msg__GimbalAttitude__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[1];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 1, 1};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *shape_info__msg__GimbalAttitude__get_individual_type_description_source(NULL),
    constructed = true;
  }
  return &source_sequence;
}
