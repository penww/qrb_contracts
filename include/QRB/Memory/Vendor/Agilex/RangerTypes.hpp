// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_VENDOR_AGILEX_RANGER_TYPES_HPP
#define QRB_VENDOR_AGILEX_RANGER_TYPES_HPP

#include "QRB/Memory/Common/Types.hpp"

#include <cstdint>
#include <type_traits>

namespace QRB {
namespace Memory {
namespace Vendor {
namespace Agilex {

/**
 * @defgroup RangerTypes AgileX Ranger Types
 * @brief Value types shared by the AgileX Ranger robot base descriptors.
 * Definitions mirror the ROS 2 package ranger_msgs of
 * https://github.com/agilexrobotics/ranger_ros2.
 * @{
 */

/** @brief Vehicle state, matching the VEHICLE_STATE_* constants of
 * ranger_msgs/SystemState. */
typedef enum : uint8_t {
  QRB_RANGER_VEHICLE_STATE_NORMAL = 0,
  QRB_RANGER_VEHICLE_STATE_ESTOP = 1,
  QRB_RANGER_VEHICLE_STATE_EXCEPTION = 2
} RangerVehicleState_e;

/** @brief Control mode, matching the CONTROL_MODE_* constants of
 * ranger_msgs/SystemState. */
typedef enum : uint8_t {
  QRB_RANGER_CONTROL_MODE_RC = 0,
  QRB_RANGER_CONTROL_MODE_CAN = 1
} RangerControlMode_e;

/**
 * @brief Motion mode, matching the MOTION_MODE_* constants of
 * ranger_msgs/SystemState and ranger_msgs/MotionState.
 */
typedef enum : uint8_t {
  QRB_RANGER_MOTION_MODE_DUAL_ACKERMAN = 0,
  QRB_RANGER_MOTION_MODE_PARALLEL = 1,
  QRB_RANGER_MOTION_MODE_SPINNING = 2,
  QRB_RANGER_MOTION_MODE_SIDE_SLIP = 3
} RangerMotionMode_e;

/** @brief Number of actuators of a Ranger robot base, the size of
 * ranger_msgs/ActuatorStateArray. */
static const uint32_t QRB_RANGER_ACTUATOR_NUM = 8U;

/**
 * @struct RangerMotorState_t
 * @brief Motor state of one actuator, matching ranger_msgs/MotorState.
 *
 * @param rpm          Motor speed in revolutions per minute.
 * @param current      Motor current in amperes.
 * @param pulseCount   Encoder pulse count.
 * @param motorAngles  Steering motor angle in radians (actuators 0..3 only,
 * else 0).
 * @param motorSpeeds  Wheel speed in m/s (actuators 0..3 only, else 0).
 */
typedef struct RangerMotorState {
  int32_t rpm{0};
  float current{0.0f};
  int32_t pulseCount{0};
  float motorAngles{0.0f};
  float motorSpeeds{0.0f};
} RangerMotorState_t;

/**
 * @struct RangerDriverState_t
 * @brief Driver state of one actuator, matching ranger_msgs/DriverState.
 *
 * @param driverVoltage      Driver input voltage in volts.
 * @param driverTemperature  Driver temperature in degrees Celsius.
 * @param motorTemperature   Motor temperature in degrees Celsius.
 * @param driverState        Driver state bit field reported by the robot.
 */
typedef struct RangerDriverState {
  float driverVoltage{0.0f};
  float driverTemperature{0.0f};
  float motorTemperature{0.0f};
  uint32_t driverState{0};
} RangerDriverState_t;

/**
 * @struct RangerActuatorState_t
 * @brief State of one actuator, matching ranger_msgs/ActuatorState.
 *
 * @param id      Actuator index, 0 to QRB_RANGER_ACTUATOR_NUM - 1.
 * @param motor   Motor state.
 * @param driver  Driver state.
 */
typedef struct RangerActuatorState {
  uint32_t id{0};
  RangerMotorState_t motor;
  RangerDriverState_t driver;
} RangerActuatorState_t;

static_assert(std::is_trivially_copyable<RangerActuatorState_t>::value,
              "RangerActuatorState_t must be trivially copyable");

/** @} */ // end of RangerTypes

} // namespace Agilex
} // namespace Vendor
} // namespace Memory
} // namespace QRB

#endif // QRB_VENDOR_AGILEX_RANGER_TYPES_HPP
