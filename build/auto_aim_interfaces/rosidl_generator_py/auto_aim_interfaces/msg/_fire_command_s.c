// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from auto_aim_interfaces:msg/FireCommand.idl
// generated code does not contain a copyright notice
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <stdbool.h>
#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "numpy/ndarrayobject.h"
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif
#include "rosidl_runtime_c/visibility_control.h"
#include "auto_aim_interfaces/msg/detail/fire_command__struct.h"
#include "auto_aim_interfaces/msg/detail/fire_command__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool auto_aim_interfaces__msg__fire_command__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[50];
    {
      char * class_name = NULL;
      char * module_name = NULL;
      {
        PyObject * class_attr = PyObject_GetAttrString(_pymsg, "__class__");
        if (class_attr) {
          PyObject * name_attr = PyObject_GetAttrString(class_attr, "__name__");
          if (name_attr) {
            class_name = (char *)PyUnicode_1BYTE_DATA(name_attr);
            Py_DECREF(name_attr);
          }
          PyObject * module_attr = PyObject_GetAttrString(class_attr, "__module__");
          if (module_attr) {
            module_name = (char *)PyUnicode_1BYTE_DATA(module_attr);
            Py_DECREF(module_attr);
          }
          Py_DECREF(class_attr);
        }
      }
      if (!class_name || !module_name) {
        return false;
      }
      snprintf(full_classname_dest, sizeof(full_classname_dest), "%s.%s", module_name, class_name);
    }
    assert(strncmp("auto_aim_interfaces.msg._fire_command.FireCommand", full_classname_dest, 49) == 0);
  }
  auto_aim_interfaces__msg__FireCommand * ros_message = _ros_message;
  {  // header
    PyObject * field = PyObject_GetAttrString(_pymsg, "header");
    if (!field) {
      return false;
    }
    if (!std_msgs__msg__header__convert_from_py(field, &ros_message->header)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // valid
    PyObject * field = PyObject_GetAttrString(_pymsg, "valid");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->valid = (Py_True == field);
    Py_DECREF(field);
  }
  {  // fire_allowed
    PyObject * field = PyObject_GetAttrString(_pymsg, "fire_allowed");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->fire_allowed = (Py_True == field);
    Py_DECREF(field);
  }
  {  // fire_trigger
    PyObject * field = PyObject_GetAttrString(_pymsg, "fire_trigger");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->fire_trigger = (Py_True == field);
    Py_DECREF(field);
  }
  {  // target_id
    PyObject * field = PyObject_GetAttrString(_pymsg, "target_id");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->target_id, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // armor_index
    PyObject * field = PyObject_GetAttrString(_pymsg, "armor_index");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->armor_index = (int32_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // yaw_error
    PyObject * field = PyObject_GetAttrString(_pymsg, "yaw_error");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->yaw_error = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // pitch_error
    PyObject * field = PyObject_GetAttrString(_pymsg, "pitch_error");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->pitch_error = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // stable_time
    PyObject * field = PyObject_GetAttrString(_pymsg, "stable_time");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->stable_time = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // aim_command_age
    PyObject * field = PyObject_GetAttrString(_pymsg, "aim_command_age");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->aim_command_age = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * auto_aim_interfaces__msg__fire_command__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of FireCommand */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("auto_aim_interfaces.msg._fire_command");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "FireCommand");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  auto_aim_interfaces__msg__FireCommand * ros_message = (auto_aim_interfaces__msg__FireCommand *)raw_ros_message;
  {  // header
    PyObject * field = NULL;
    field = std_msgs__msg__header__convert_to_py(&ros_message->header);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "header", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // valid
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->valid ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "valid", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // fire_allowed
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->fire_allowed ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "fire_allowed", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // fire_trigger
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->fire_trigger ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "fire_trigger", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // target_id
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->target_id.data,
      strlen(ros_message->target_id.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "target_id", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // armor_index
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->armor_index);
    {
      int rc = PyObject_SetAttrString(_pymessage, "armor_index", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // yaw_error
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->yaw_error);
    {
      int rc = PyObject_SetAttrString(_pymessage, "yaw_error", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // pitch_error
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->pitch_error);
    {
      int rc = PyObject_SetAttrString(_pymessage, "pitch_error", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // stable_time
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->stable_time);
    {
      int rc = PyObject_SetAttrString(_pymessage, "stable_time", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // aim_command_age
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->aim_command_age);
    {
      int rc = PyObject_SetAttrString(_pymessage, "aim_command_age", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
