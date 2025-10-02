// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from shape_info:msg/GimbalAttitude.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "shape_info/msg/gimbal_attitude.h"


#ifndef SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__FUNCTIONS_H_
#define SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/action_type_support_struct.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/service_type_support_struct.h"
#include "rosidl_runtime_c/type_description/type_description__struct.h"
#include "rosidl_runtime_c/type_description/type_source__struct.h"
#include "rosidl_runtime_c/type_hash.h"
#include "rosidl_runtime_c/visibility_control.h"
#include "shape_info/msg/rosidl_generator_c__visibility_control.h"

#include "shape_info/msg/detail/gimbal_attitude__struct.h"

/// Initialize msg/GimbalAttitude message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * shape_info__msg__GimbalAttitude
 * )) before or use
 * shape_info__msg__GimbalAttitude__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
bool
shape_info__msg__GimbalAttitude__init(shape_info__msg__GimbalAttitude * msg);

/// Finalize msg/GimbalAttitude message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
void
shape_info__msg__GimbalAttitude__fini(shape_info__msg__GimbalAttitude * msg);

/// Create msg/GimbalAttitude message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * shape_info__msg__GimbalAttitude__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
shape_info__msg__GimbalAttitude *
shape_info__msg__GimbalAttitude__create(void);

/// Destroy msg/GimbalAttitude message.
/**
 * It calls
 * shape_info__msg__GimbalAttitude__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
void
shape_info__msg__GimbalAttitude__destroy(shape_info__msg__GimbalAttitude * msg);

/// Check for msg/GimbalAttitude message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
bool
shape_info__msg__GimbalAttitude__are_equal(const shape_info__msg__GimbalAttitude * lhs, const shape_info__msg__GimbalAttitude * rhs);

/// Copy a msg/GimbalAttitude message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
bool
shape_info__msg__GimbalAttitude__copy(
  const shape_info__msg__GimbalAttitude * input,
  shape_info__msg__GimbalAttitude * output);

/// Retrieve pointer to the hash of the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_shape_info
const rosidl_type_hash_t *
shape_info__msg__GimbalAttitude__get_type_hash(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_shape_info
const rosidl_runtime_c__type_description__TypeDescription *
shape_info__msg__GimbalAttitude__get_type_description(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the single raw source text that defined this type.
ROSIDL_GENERATOR_C_PUBLIC_shape_info
const rosidl_runtime_c__type_description__TypeSource *
shape_info__msg__GimbalAttitude__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the recursive raw sources that defined the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_shape_info
const rosidl_runtime_c__type_description__TypeSource__Sequence *
shape_info__msg__GimbalAttitude__get_type_description_sources(
  const rosidl_message_type_support_t * type_support);

/// Initialize array of msg/GimbalAttitude messages.
/**
 * It allocates the memory for the number of elements and calls
 * shape_info__msg__GimbalAttitude__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
bool
shape_info__msg__GimbalAttitude__Sequence__init(shape_info__msg__GimbalAttitude__Sequence * array, size_t size);

/// Finalize array of msg/GimbalAttitude messages.
/**
 * It calls
 * shape_info__msg__GimbalAttitude__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
void
shape_info__msg__GimbalAttitude__Sequence__fini(shape_info__msg__GimbalAttitude__Sequence * array);

/// Create array of msg/GimbalAttitude messages.
/**
 * It allocates the memory for the array and calls
 * shape_info__msg__GimbalAttitude__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
shape_info__msg__GimbalAttitude__Sequence *
shape_info__msg__GimbalAttitude__Sequence__create(size_t size);

/// Destroy array of msg/GimbalAttitude messages.
/**
 * It calls
 * shape_info__msg__GimbalAttitude__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
void
shape_info__msg__GimbalAttitude__Sequence__destroy(shape_info__msg__GimbalAttitude__Sequence * array);

/// Check for msg/GimbalAttitude message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
bool
shape_info__msg__GimbalAttitude__Sequence__are_equal(const shape_info__msg__GimbalAttitude__Sequence * lhs, const shape_info__msg__GimbalAttitude__Sequence * rhs);

/// Copy an array of msg/GimbalAttitude messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_shape_info
bool
shape_info__msg__GimbalAttitude__Sequence__copy(
  const shape_info__msg__GimbalAttitude__Sequence * input,
  shape_info__msg__GimbalAttitude__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // SHAPE_INFO__MSG__DETAIL__GIMBAL_ATTITUDE__FUNCTIONS_H_
