// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from shape_info:msg/ShapeInfo.idl
// generated code does not contain a copyright notice

#include "shape_info/msg/detail/shape_info__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_shape_info
const rosidl_type_hash_t *
shape_info__msg__ShapeInfo__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x87, 0x8c, 0x87, 0xff, 0x19, 0xdc, 0x5c, 0x88,
      0xd4, 0x40, 0x4a, 0x4e, 0xb1, 0xe5, 0xe0, 0xf9,
      0xb2, 0x6f, 0xa7, 0x35, 0x4e, 0xb2, 0x90, 0x92,
      0xc9, 0xe0, 0xea, 0x29, 0xf2, 0x11, 0xd7, 0x08,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types

// Hashes for external referenced types
#ifndef NDEBUG
#endif

static char shape_info__msg__ShapeInfo__TYPE_NAME[] = "shape_info/msg/ShapeInfo";

// Define type names, field names, and default values
static char shape_info__msg__ShapeInfo__FIELD_NAME__shape_id[] = "shape_id";
static char shape_info__msg__ShapeInfo__FIELD_NAME__x[] = "x";
static char shape_info__msg__ShapeInfo__FIELD_NAME__y[] = "y";
static char shape_info__msg__ShapeInfo__FIELD_NAME__r[] = "r";

static rosidl_runtime_c__type_description__Field shape_info__msg__ShapeInfo__FIELDS[] = {
  {
    {shape_info__msg__ShapeInfo__FIELD_NAME__shape_id, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {shape_info__msg__ShapeInfo__FIELD_NAME__x, 1, 1},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {shape_info__msg__ShapeInfo__FIELD_NAME__y, 1, 1},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {shape_info__msg__ShapeInfo__FIELD_NAME__r, 1, 1},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
shape_info__msg__ShapeInfo__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {shape_info__msg__ShapeInfo__TYPE_NAME, 24, 24},
      {shape_info__msg__ShapeInfo__FIELDS, 4, 4},
    },
    {NULL, 0, 0},
  };
  if (!constructed) {
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "int16 shape_id\n"
  "int16 x\n"
  "int16 y\n"
  "int16 r ";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
shape_info__msg__ShapeInfo__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {shape_info__msg__ShapeInfo__TYPE_NAME, 24, 24},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 39, 39},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
shape_info__msg__ShapeInfo__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[1];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 1, 1};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *shape_info__msg__ShapeInfo__get_individual_type_description_source(NULL),
    constructed = true;
  }
  return &source_sequence;
}
