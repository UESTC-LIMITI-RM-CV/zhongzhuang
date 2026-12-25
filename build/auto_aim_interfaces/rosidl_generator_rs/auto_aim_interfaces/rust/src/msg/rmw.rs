#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__Armor() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__Armor__init(msg: *mut Armor) -> bool;
    fn auto_aim_interfaces__msg__Armor__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Armor>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__Armor__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Armor>);
    fn auto_aim_interfaces__msg__Armor__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Armor>, out_seq: *mut rosidl_runtime_rs::Sequence<Armor>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__Armor
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Armor {

    // This member is not documented.
    #[allow(missing_docs)]
    pub number: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub type_: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub color: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub distance_to_image_center: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::rmw::Pose,


    // This member is not documented.
    #[allow(missing_docs)]
    pub kpts: rosidl_runtime_rs::Sequence<geometry_msgs::msg::rmw::Point>,

}



impl Default for Armor {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__Armor__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__Armor__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Armor {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Armor__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Armor__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Armor__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Armor {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Armor where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/Armor";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__Armor() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__Armors() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__Armors__init(msg: *mut Armors) -> bool;
    fn auto_aim_interfaces__msg__Armors__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Armors>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__Armors__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Armors>);
    fn auto_aim_interfaces__msg__Armors__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Armors>, out_seq: *mut rosidl_runtime_rs::Sequence<Armors>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__Armors
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Armors {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub armors: rosidl_runtime_rs::Sequence<super::super::msg::rmw::Armor>,

}



impl Default for Armors {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__Armors__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__Armors__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Armors {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Armors__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Armors__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Armors__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Armors {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Armors where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/Armors";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__Armors() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__Target() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__Target__init(msg: *mut Target) -> bool;
    fn auto_aim_interfaces__msg__Target__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Target>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__Target__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Target>);
    fn auto_aim_interfaces__msg__Target__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Target>, out_seq: *mut rosidl_runtime_rs::Sequence<Target>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__Target
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Target {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub tracking: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub armors_num: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position: geometry_msgs::msg::rmw::Point,


    // This member is not documented.
    #[allow(missing_docs)]
    pub velocity: geometry_msgs::msg::rmw::Vector3,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub v_yaw: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub radius_1: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub radius_2: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub dz: f64,

}



impl Default for Target {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__Target__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__Target__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Target {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Target__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Target__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Target__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Target {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Target where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/Target";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__Target() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__DebugLight() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__DebugLight__init(msg: *mut DebugLight) -> bool;
    fn auto_aim_interfaces__msg__DebugLight__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DebugLight>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__DebugLight__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DebugLight>);
    fn auto_aim_interfaces__msg__DebugLight__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DebugLight>, out_seq: *mut rosidl_runtime_rs::Sequence<DebugLight>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__DebugLight
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DebugLight {

    // This member is not documented.
    #[allow(missing_docs)]
    pub center_x: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub is_light: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub ratio: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angle: f32,

}



impl Default for DebugLight {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__DebugLight__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__DebugLight__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DebugLight {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugLight__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugLight__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugLight__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DebugLight {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DebugLight where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/DebugLight";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__DebugLight() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__DebugLights() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__DebugLights__init(msg: *mut DebugLights) -> bool;
    fn auto_aim_interfaces__msg__DebugLights__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DebugLights>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__DebugLights__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DebugLights>);
    fn auto_aim_interfaces__msg__DebugLights__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DebugLights>, out_seq: *mut rosidl_runtime_rs::Sequence<DebugLights>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__DebugLights
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DebugLights {

    // This member is not documented.
    #[allow(missing_docs)]
    pub data: rosidl_runtime_rs::Sequence<super::super::msg::rmw::DebugLight>,

}



impl Default for DebugLights {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__DebugLights__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__DebugLights__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DebugLights {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugLights__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugLights__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugLights__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DebugLights {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DebugLights where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/DebugLights";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__DebugLights() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__DebugArmor() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__DebugArmor__init(msg: *mut DebugArmor) -> bool;
    fn auto_aim_interfaces__msg__DebugArmor__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DebugArmor>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__DebugArmor__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DebugArmor>);
    fn auto_aim_interfaces__msg__DebugArmor__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DebugArmor>, out_seq: *mut rosidl_runtime_rs::Sequence<DebugArmor>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__DebugArmor
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DebugArmor {

    // This member is not documented.
    #[allow(missing_docs)]
    pub center_x: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub type_: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub light_ratio: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub center_distance: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angle: f32,

}



impl Default for DebugArmor {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__DebugArmor__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__DebugArmor__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DebugArmor {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugArmor__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugArmor__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugArmor__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DebugArmor {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DebugArmor where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/DebugArmor";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__DebugArmor() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__DebugArmors() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__DebugArmors__init(msg: *mut DebugArmors) -> bool;
    fn auto_aim_interfaces__msg__DebugArmors__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DebugArmors>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__DebugArmors__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DebugArmors>);
    fn auto_aim_interfaces__msg__DebugArmors__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DebugArmors>, out_seq: *mut rosidl_runtime_rs::Sequence<DebugArmors>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__DebugArmors
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DebugArmors {

    // This member is not documented.
    #[allow(missing_docs)]
    pub data: rosidl_runtime_rs::Sequence<super::super::msg::rmw::DebugArmor>,

}



impl Default for DebugArmors {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__DebugArmors__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__DebugArmors__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DebugArmors {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugArmors__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugArmors__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__DebugArmors__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DebugArmors {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DebugArmors where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/DebugArmors";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__DebugArmors() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__TrackerInfo() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__TrackerInfo__init(msg: *mut TrackerInfo) -> bool;
    fn auto_aim_interfaces__msg__TrackerInfo__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<TrackerInfo>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__TrackerInfo__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<TrackerInfo>);
    fn auto_aim_interfaces__msg__TrackerInfo__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<TrackerInfo>, out_seq: *mut rosidl_runtime_rs::Sequence<TrackerInfo>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__TrackerInfo
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Difference between the current measurement and prediction

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TrackerInfo {

    // This member is not documented.
    #[allow(missing_docs)]
    pub position_diff: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw_diff: f64,

    /// Unfiltered position and yaw
    pub position: geometry_msgs::msg::rmw::Point,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw: f64,

}



impl Default for TrackerInfo {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__TrackerInfo__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__TrackerInfo__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for TrackerInfo {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__TrackerInfo__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__TrackerInfo__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__TrackerInfo__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for TrackerInfo {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for TrackerInfo where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/TrackerInfo";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__TrackerInfo() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__TimeInfo() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__TimeInfo__init(msg: *mut TimeInfo) -> bool;
    fn auto_aim_interfaces__msg__TimeInfo__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<TimeInfo>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__TimeInfo__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<TimeInfo>);
    fn auto_aim_interfaces__msg__TimeInfo__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<TimeInfo>, out_seq: *mut rosidl_runtime_rs::Sequence<TimeInfo>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__TimeInfo
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TimeInfo {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub time: i64,

}



impl Default for TimeInfo {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__TimeInfo__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__TimeInfo__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for TimeInfo {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__TimeInfo__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__TimeInfo__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__TimeInfo__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for TimeInfo {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for TimeInfo where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/TimeInfo";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__TimeInfo() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__Globalangle() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__Globalangle__init(msg: *mut Globalangle) -> bool;
    fn auto_aim_interfaces__msg__Globalangle__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Globalangle>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__Globalangle__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Globalangle>);
    fn auto_aim_interfaces__msg__Globalangle__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Globalangle>, out_seq: *mut rosidl_runtime_rs::Sequence<Globalangle>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__Globalangle
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Globalangle {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pitch: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub valid: bool,

}



impl Default for Globalangle {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__Globalangle__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__Globalangle__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Globalangle {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Globalangle__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Globalangle__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__Globalangle__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Globalangle {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Globalangle where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/Globalangle";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__Globalangle() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__SelectedArmor() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__SelectedArmor__init(msg: *mut SelectedArmor) -> bool;
    fn auto_aim_interfaces__msg__SelectedArmor__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SelectedArmor>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__SelectedArmor__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SelectedArmor>);
    fn auto_aim_interfaces__msg__SelectedArmor__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SelectedArmor>, out_seq: *mut rosidl_runtime_rs::Sequence<SelectedArmor>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__SelectedArmor
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SelectedArmor {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub valid: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub target_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub armor_index: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub armors_num: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::rmw::Pose,


    // This member is not documented.
    #[allow(missing_docs)]
    pub predicted_yaw: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub priority: f64,

}



impl Default for SelectedArmor {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__SelectedArmor__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__SelectedArmor__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SelectedArmor {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__SelectedArmor__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__SelectedArmor__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__SelectedArmor__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SelectedArmor {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SelectedArmor where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/SelectedArmor";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__SelectedArmor() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__AimCommand() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__AimCommand__init(msg: *mut AimCommand) -> bool;
    fn auto_aim_interfaces__msg__AimCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AimCommand>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__AimCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AimCommand>);
    fn auto_aim_interfaces__msg__AimCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AimCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<AimCommand>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__AimCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AimCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub valid: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub target_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub armor_index: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub predicted_position: geometry_msgs::msg::rmw::Point,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pitch: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub distance: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub flight_time: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub bullet_speed: f64,

}



impl Default for AimCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__AimCommand__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__AimCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AimCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__AimCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__AimCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__AimCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AimCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AimCommand where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/AimCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__AimCommand() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__FireCommand() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__FireCommand__init(msg: *mut FireCommand) -> bool;
    fn auto_aim_interfaces__msg__FireCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<FireCommand>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__FireCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<FireCommand>);
    fn auto_aim_interfaces__msg__FireCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<FireCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<FireCommand>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__FireCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct FireCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub valid: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fire_allowed: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fire_trigger: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub target_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub armor_index: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw_error: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pitch_error: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stable_time: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub aim_command_age: f64,

}



impl Default for FireCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__FireCommand__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__FireCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for FireCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__FireCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__FireCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__FireCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for FireCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for FireCommand where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/FireCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__FireCommand() }
  }
}


#[link(name = "auto_aim_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__ImuEulerData() -> *const std::ffi::c_void;
}

#[link(name = "auto_aim_interfaces__rosidl_generator_c")]
extern "C" {
    fn auto_aim_interfaces__msg__ImuEulerData__init(msg: *mut ImuEulerData) -> bool;
    fn auto_aim_interfaces__msg__ImuEulerData__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ImuEulerData>, size: usize) -> bool;
    fn auto_aim_interfaces__msg__ImuEulerData__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ImuEulerData>);
    fn auto_aim_interfaces__msg__ImuEulerData__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ImuEulerData>, out_seq: *mut rosidl_runtime_rs::Sequence<ImuEulerData>) -> bool;
}

// Corresponds to auto_aim_interfaces__msg__ImuEulerData
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ImuEulerData {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub roll: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pitch: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular_velocity_x: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular_velocity_y: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular_velocity_z: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub linear_acceleration_x: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub linear_acceleration_y: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub linear_acceleration_z: f32,

}



impl Default for ImuEulerData {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auto_aim_interfaces__msg__ImuEulerData__init(&mut msg as *mut _) {
        panic!("Call to auto_aim_interfaces__msg__ImuEulerData__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ImuEulerData {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__ImuEulerData__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__ImuEulerData__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auto_aim_interfaces__msg__ImuEulerData__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ImuEulerData {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ImuEulerData where Self: Sized {
  const TYPE_NAME: &'static str = "auto_aim_interfaces/msg/ImuEulerData";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auto_aim_interfaces__msg__ImuEulerData() }
  }
}


