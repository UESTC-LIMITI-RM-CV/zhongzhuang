# generated from rosidl_generator_py/resource/_idl.py.em
# with input from auto_aim_interfaces:msg/FireCommand.idl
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


class Metaclass_FireCommand(type):
    """Metaclass of message 'FireCommand'."""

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
                'auto_aim_interfaces.msg.FireCommand')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__fire_command
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__fire_command
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__fire_command
            cls._TYPE_SUPPORT = module.type_support_msg__msg__fire_command
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__fire_command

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


class FireCommand(metaclass=Metaclass_FireCommand):
    """Message class 'FireCommand'."""

    __slots__ = [
        '_header',
        '_valid',
        '_fire_allowed',
        '_fire_trigger',
        '_target_id',
        '_armor_index',
        '_yaw_error',
        '_pitch_error',
        '_stable_time',
        '_aim_command_age',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'valid': 'boolean',
        'fire_allowed': 'boolean',
        'fire_trigger': 'boolean',
        'target_id': 'string',
        'armor_index': 'int32',
        'yaw_error': 'double',
        'pitch_error': 'double',
        'stable_time': 'double',
        'aim_command_age': 'double',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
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
        self.valid = kwargs.get('valid', bool())
        self.fire_allowed = kwargs.get('fire_allowed', bool())
        self.fire_trigger = kwargs.get('fire_trigger', bool())
        self.target_id = kwargs.get('target_id', str())
        self.armor_index = kwargs.get('armor_index', int())
        self.yaw_error = kwargs.get('yaw_error', float())
        self.pitch_error = kwargs.get('pitch_error', float())
        self.stable_time = kwargs.get('stable_time', float())
        self.aim_command_age = kwargs.get('aim_command_age', float())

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
        if self.valid != other.valid:
            return False
        if self.fire_allowed != other.fire_allowed:
            return False
        if self.fire_trigger != other.fire_trigger:
            return False
        if self.target_id != other.target_id:
            return False
        if self.armor_index != other.armor_index:
            return False
        if self.yaw_error != other.yaw_error:
            return False
        if self.pitch_error != other.pitch_error:
            return False
        if self.stable_time != other.stable_time:
            return False
        if self.aim_command_age != other.aim_command_age:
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
    def valid(self):
        """Message field 'valid'."""
        return self._valid

    @valid.setter
    def valid(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'valid' field must be of type 'bool'"
        self._valid = value

    @builtins.property
    def fire_allowed(self):
        """Message field 'fire_allowed'."""
        return self._fire_allowed

    @fire_allowed.setter
    def fire_allowed(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'fire_allowed' field must be of type 'bool'"
        self._fire_allowed = value

    @builtins.property
    def fire_trigger(self):
        """Message field 'fire_trigger'."""
        return self._fire_trigger

    @fire_trigger.setter
    def fire_trigger(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'fire_trigger' field must be of type 'bool'"
        self._fire_trigger = value

    @builtins.property
    def target_id(self):
        """Message field 'target_id'."""
        return self._target_id

    @target_id.setter
    def target_id(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'target_id' field must be of type 'str'"
        self._target_id = value

    @builtins.property
    def armor_index(self):
        """Message field 'armor_index'."""
        return self._armor_index

    @armor_index.setter
    def armor_index(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'armor_index' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'armor_index' field must be an integer in [-2147483648, 2147483647]"
        self._armor_index = value

    @builtins.property
    def yaw_error(self):
        """Message field 'yaw_error'."""
        return self._yaw_error

    @yaw_error.setter
    def yaw_error(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'yaw_error' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'yaw_error' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._yaw_error = value

    @builtins.property
    def pitch_error(self):
        """Message field 'pitch_error'."""
        return self._pitch_error

    @pitch_error.setter
    def pitch_error(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'pitch_error' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'pitch_error' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._pitch_error = value

    @builtins.property
    def stable_time(self):
        """Message field 'stable_time'."""
        return self._stable_time

    @stable_time.setter
    def stable_time(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'stable_time' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'stable_time' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._stable_time = value

    @builtins.property
    def aim_command_age(self):
        """Message field 'aim_command_age'."""
        return self._aim_command_age

    @aim_command_age.setter
    def aim_command_age(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'aim_command_age' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'aim_command_age' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._aim_command_age = value
