// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from shape_info:msg/GimbalAttitude.idl
// generated code does not contain a copyright notice
#include "shape_info/msg/detail/gimbal_attitude__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


bool
shape_info__msg__GimbalAttitude__init(shape_info__msg__GimbalAttitude * msg)
{
  if (!msg) {
    return false;
  }
  // roll
  // pitch
  // yaw
  return true;
}

void
shape_info__msg__GimbalAttitude__fini(shape_info__msg__GimbalAttitude * msg)
{
  if (!msg) {
    return;
  }
  // roll
  // pitch
  // yaw
}

bool
shape_info__msg__GimbalAttitude__are_equal(const shape_info__msg__GimbalAttitude * lhs, const shape_info__msg__GimbalAttitude * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // roll
  if (lhs->roll != rhs->roll) {
    return false;
  }
  // pitch
  if (lhs->pitch != rhs->pitch) {
    return false;
  }
  // yaw
  if (lhs->yaw != rhs->yaw) {
    return false;
  }
  return true;
}

bool
shape_info__msg__GimbalAttitude__copy(
  const shape_info__msg__GimbalAttitude * input,
  shape_info__msg__GimbalAttitude * output)
{
  if (!input || !output) {
    return false;
  }
  // roll
  output->roll = input->roll;
  // pitch
  output->pitch = input->pitch;
  // yaw
  output->yaw = input->yaw;
  return true;
}

shape_info__msg__GimbalAttitude *
shape_info__msg__GimbalAttitude__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  shape_info__msg__GimbalAttitude * msg = (shape_info__msg__GimbalAttitude *)allocator.allocate(sizeof(shape_info__msg__GimbalAttitude), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(shape_info__msg__GimbalAttitude));
  bool success = shape_info__msg__GimbalAttitude__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
shape_info__msg__GimbalAttitude__destroy(shape_info__msg__GimbalAttitude * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    shape_info__msg__GimbalAttitude__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
shape_info__msg__GimbalAttitude__Sequence__init(shape_info__msg__GimbalAttitude__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  shape_info__msg__GimbalAttitude * data = NULL;

  if (size) {
    data = (shape_info__msg__GimbalAttitude *)allocator.zero_allocate(size, sizeof(shape_info__msg__GimbalAttitude), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = shape_info__msg__GimbalAttitude__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        shape_info__msg__GimbalAttitude__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
shape_info__msg__GimbalAttitude__Sequence__fini(shape_info__msg__GimbalAttitude__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      shape_info__msg__GimbalAttitude__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

shape_info__msg__GimbalAttitude__Sequence *
shape_info__msg__GimbalAttitude__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  shape_info__msg__GimbalAttitude__Sequence * array = (shape_info__msg__GimbalAttitude__Sequence *)allocator.allocate(sizeof(shape_info__msg__GimbalAttitude__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = shape_info__msg__GimbalAttitude__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
shape_info__msg__GimbalAttitude__Sequence__destroy(shape_info__msg__GimbalAttitude__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    shape_info__msg__GimbalAttitude__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
shape_info__msg__GimbalAttitude__Sequence__are_equal(const shape_info__msg__GimbalAttitude__Sequence * lhs, const shape_info__msg__GimbalAttitude__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!shape_info__msg__GimbalAttitude__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
shape_info__msg__GimbalAttitude__Sequence__copy(
  const shape_info__msg__GimbalAttitude__Sequence * input,
  shape_info__msg__GimbalAttitude__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(shape_info__msg__GimbalAttitude);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    shape_info__msg__GimbalAttitude * data =
      (shape_info__msg__GimbalAttitude *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!shape_info__msg__GimbalAttitude__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          shape_info__msg__GimbalAttitude__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!shape_info__msg__GimbalAttitude__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
