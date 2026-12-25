# generated from rosidl_generator_py/resource/_idl.py.em
# with input from auto_aim_interfaces:msg/ImuEulerData.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ImuEulerData(type):
    """Metaclass of message 'ImuEulerData'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('auto_aim_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'auto_aim_interfaces.msg.ImuEulerData')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__imu_euler_data
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__imu_euler_data
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__imu_euler_data
            cls._TYPE_SUPPORT = module.type_support_msg__msg__imu_euler_data
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__imu_euler_data

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class ImuEulerData(metaclass=Metaclass_ImuEulerData):
    """Message class 'ImuEulerData'."""

    __slots__ = [
        '_header',
        '_roll',
        '_pitch',
        '_yaw',
        '_angular_velocity_x',
        '_angular_velocity_y',
        '_angular_velocity_z',
        '_linear_acceleration_x',
        '_linear_acceleration_y',
        '_linear_acceleration_z',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'roll': 'float',
        'pitch': 'float',
        'yaw': 'float',
        'angular_velocity_x': 'float',
        'angular_velocity_y': 'float',
        'angular_velocity_z': 'float',
        'linear_acceleration_x': 'float',
        'linear_acceleration_y': 'float',
        'linear_acceleration_z': 'float',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        if 'check_fields' in kwargs:
            self._check_fields = kwargs['check_fields']
        else:
            self._check_fields = ros_python_check_fields == '1'
        if self._check_fields:
            assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
                'Invalid arguments passed to constructor: %s' % \
                ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.roll = kwargs.get('roll', float())
        self.pitch = kwargs.get('pitch', float())
        self.yaw = kwargs.get('yaw', float())
        self.angular_velocity_x = kwargs.get('angular_velocity_x', float())
        self.angular_velocity_y = kwargs.get('angular_velocity_y', float())
        self.angular_velocity_z = kwargs.get('angular_velocity_z', float())
        self.linear_acceleration_x = kwargs.get('linear_acceleration_x', float())
        self.linear_acceleration_y = kwargs.get('linear_acceleration_y', float())
        self.linear_acceleration_z = kwargs.get('linear_acceleration_z', float())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.get_fields_and_field_types().keys(), self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    if self._check_fields:
                        assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.header != other.header:
            return False
        if self.roll != other.roll:
            return False
        if self.pitch != other.pitch:
            return False
        if self.yaw != other.yaw:
            return False
        if self.angular_velocity_x != other.angular_velocity_x:
            return False
        if self.angular_velocity_y != other.angular_velocity_y:
            return False
        if self.angular_velocity_z != other.angular_velocity_z:
            return False
        if self.linear_acceleration_x != other.linear_acceleration_x:
            return False
        if self.linear_acceleration_y != other.linear_acceleration_y:
            return False
        if self.linear_acceleration_z != other.linear_acceleration_z:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def header(self):
        """Message field 'header'."""
        return self._header

    @header.setter
    def header(self, value):
        if self._check_fields:
            from std_msgs.msg import Header
            assert \
                isinstance(value, Header), \
                "The 'header' field must be a sub message of type 'Header'"
        self._header = value

    @builtins.property
    def roll(self):
        """Message field 'roll'."""
        return self._roll

    @roll.setter
    def roll(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'roll' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'roll' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._roll = value

    @builtins.property
    def pitch(self):
        """Message field 'pitch'."""
        return self._pitch

    @pitch.setter
    def pitch(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'pitch' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'pitch' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._pitch = value

    @builtins.property
    def yaw(self):
        """Message field 'yaw'."""
        return self._yaw

    @yaw.setter
    def yaw(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'yaw' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'yaw' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._yaw = value

    @builtins.property
    def angular_velocity_x(self):
        """Message field 'angular_velocity_x'."""
        return self._angular_velocity_x

    @angular_velocity_x.setter
    def angular_velocity_x(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'angular_velocity_x' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'angular_velocity_x' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._angular_velocity_x = value

    @builtins.property
    def angular_velocity_y(self):
        """Message field 'angular_velocity_y'."""
        return self._angular_velocity_y

    @angular_velocity_y.setter
    def angular_velocity_y(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'angular_velocity_y' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'angular_velocity_y' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._angular_velocity_y = value

    @builtins.property
    def angular_velocity_z(self):
        """Message field 'angular_velocity_z'."""
        return self._angular_velocity_z

    @angular_velocity_z.setter
    def angular_velocity_z(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'angular_velocity_z' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'angular_velocity_z' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._angular_velocity_z = value

    @builtins.property
    def linear_acceleration_x(self):
        """Message field 'linear_acceleration_x'."""
        return self._linear_acceleration_x

    @linear_acceleration_x.setter
    def linear_acceleration_x(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'linear_acceleration_x' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'linear_acceleration_x' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._linear_acceleration_x = value

    @builtins.property
    def linear_acceleration_y(self):
        """Message field 'linear_acceleration_y'."""
        return self._linear_acceleration_y

    @linear_acceleration_y.setter
    def linear_acceleration_y(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'linear_acceleration_y' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'linear_acceleration_y' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._linear_acceleration_y = value

    @builtins.property
    def linear_acceleration_z(self):
        """Message field 'linear_acceleration_z'."""
        return self._linear_acceleration_z

    @linear_acceleration_z.setter
    def linear_acceleration_z(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'linear_acceleration_z' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'linear_acceleration_z' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._linear_acceleration_z = value
