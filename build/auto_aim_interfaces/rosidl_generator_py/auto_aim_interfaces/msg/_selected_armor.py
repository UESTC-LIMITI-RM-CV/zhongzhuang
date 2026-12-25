# generated from rosidl_generator_py/resource/_idl.py.em
# with input from auto_aim_interfaces:msg/SelectedArmor.idl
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


class Metaclass_SelectedArmor(type):
    """Metaclass of message 'SelectedArmor'."""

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
                'auto_aim_interfaces.msg.SelectedArmor')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__selected_armor
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__selected_armor
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__selected_armor
            cls._TYPE_SUPPORT = module.type_support_msg__msg__selected_armor
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__selected_armor

            from geometry_msgs.msg import Pose
            if Pose.__class__._TYPE_SUPPORT is None:
                Pose.__class__.__import_type_support__()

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


class SelectedArmor(metaclass=Metaclass_SelectedArmor):
    """Message class 'SelectedArmor'."""

    __slots__ = [
        '_header',
        '_valid',
        '_target_id',
        '_armor_index',
        '_armors_num',
        '_pose',
        '_predicted_yaw',
        '_priority',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'valid': 'boolean',
        'target_id': 'string',
        'armor_index': 'int32',
        'armors_num': 'int32',
        'pose': 'geometry_msgs/Pose',
        'predicted_yaw': 'double',
        'priority': 'double',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'Pose'),  # noqa: E501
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
        self.target_id = kwargs.get('target_id', str())
        self.armor_index = kwargs.get('armor_index', int())
        self.armors_num = kwargs.get('armors_num', int())
        from geometry_msgs.msg import Pose
        self.pose = kwargs.get('pose', Pose())
        self.predicted_yaw = kwargs.get('predicted_yaw', float())
        self.priority = kwargs.get('priority', float())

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
        if self.target_id != other.target_id:
            return False
        if self.armor_index != other.armor_index:
            return False
        if self.armors_num != other.armors_num:
            return False
        if self.pose != other.pose:
            return False
        if self.predicted_yaw != other.predicted_yaw:
            return False
        if self.priority != other.priority:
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
    def armors_num(self):
        """Message field 'armors_num'."""
        return self._armors_num

    @armors_num.setter
    def armors_num(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'armors_num' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'armors_num' field must be an integer in [-2147483648, 2147483647]"
        self._armors_num = value

    @builtins.property
    def pose(self):
        """Message field 'pose'."""
        return self._pose

    @pose.setter
    def pose(self, value):
        if self._check_fields:
            from geometry_msgs.msg import Pose
            assert \
                isinstance(value, Pose), \
                "The 'pose' field must be a sub message of type 'Pose'"
        self._pose = value

    @builtins.property
    def predicted_yaw(self):
        """Message field 'predicted_yaw'."""
        return self._predicted_yaw

    @predicted_yaw.setter
    def predicted_yaw(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'predicted_yaw' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'predicted_yaw' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._predicted_yaw = value

    @builtins.property
    def priority(self):
        """Message field 'priority'."""
        return self._priority

    @priority.setter
    def priority(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'priority' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'priority' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._priority = value
