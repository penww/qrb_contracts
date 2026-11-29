// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_VENDOR_AGILEX_ACTUATOR_STATE_ARRAY_DESCRIPTOR_HPP
#define QRB_VENDOR_AGILEX_ACTUATOR_STATE_ARRAY_DESCRIPTOR_HPP

#include "QC/Infras/Memory/BufferDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/RangerTypes.hpp"

#include <array>
#include <cstdint>
#include <utility>

namespace QRB {
namespace Memory {
namespace Vendor {
namespace Agilex {

/**
 * @addtogroup RoboticsMemory Robotics Memory Descriptors
 * @{
 */

/**
 * @struct RangerActuatorStateArrayDescriptor_t
 * @brief Descriptor for the state of every actuator of an AgileX Ranger robot
 * base.
 *
 * Extends @c QC::Memory::BufferDescriptor_t to carry one actuator state report.
 * The layout mirrors the ROS 2 message @c ranger_msgs/ActuatorStateArray of <a
 * href="https://github.com/agilexrobotics/ranger_ros2">ranger_ros2</a>.
 * ranger_ros2 always publishes QRB_RANGER_ACTUATOR_NUM entries, so the array is
 * fixed-size and inline instead of being kept in the DMA buffer.
 *
 * Inherited Members from QC::Memory::BufferDescriptor_t: see @c
 * OdometryDescriptor_t. The type tag is @c QC_BUFFER_TYPE_CUSTOM_4, shared with
 * the other descriptors without a tag of their own, tell them apart by C++
 * type.
 *
 * New Members:
 * @param timestampNs  Timestamp in nanoseconds, matching ROS 2
 * std_msgs/Header.stamp.
 * @param frameId      Coordinate frame, matching ROS 2 std_msgs/Header.frame_id
 * (empty in ranger_ros2).
 * @param stateCount   Number of valid entries of @c states, at most
 * QRB_RANGER_ACTUATOR_NUM.
 * @param states       The actuator states, entry i is actuator i.
 */
typedef struct RangerActuatorStateArrayDescriptor
    : public QC::Memory::BufferDescriptor_t {
public:
  RangerActuatorStateArrayDescriptor()
      : QC::Memory::BufferDescriptor_t(), timestampNs(0) {
    type = QC::QC_BUFFER_TYPE_CUSTOM_4;
  }

  ~RangerActuatorStateArrayDescriptor() override = default;

  RangerActuatorStateArrayDescriptor(
      const RangerActuatorStateArrayDescriptor &other) = default;
  RangerActuatorStateArrayDescriptor(
      RangerActuatorStateArrayDescriptor &&other) = default;

  // Inherit the other assignment overloads of the base class, as qcnode
  // descriptors do.
  using QC::Memory::BufferDescriptor_t::operator=;

  /**
   * @brief Copy-assign from a base @c BufferDescriptor_t.
   *
   * Copies all base-class fields; state fields are left unchanged so the caller
   * can set them afterwards.
   */
  RangerActuatorStateArrayDescriptor &
  operator=(const QC::Memory::BufferDescriptor_t &other) noexcept override;

  /** @brief Copy-assign from another @c RangerActuatorStateArrayDescriptor_t.
   */
  RangerActuatorStateArrayDescriptor &
  operator=(const RangerActuatorStateArrayDescriptor &other) noexcept;

  /** @brief Move-assign from another @c RangerActuatorStateArrayDescriptor_t.
   */
  RangerActuatorStateArrayDescriptor &
  operator=(RangerActuatorStateArrayDescriptor &&other) noexcept;

  /** @brief Copy-assign from the root @c QCBufferDescriptorBase_t. */
  RangerActuatorStateArrayDescriptor &operator=(
      const QC::Memory::QCBufferDescriptorBase_t &other) noexcept override;

  // -------------------------------------------------------------------------
  // Data members
  // -------------------------------------------------------------------------

  uint64_t timestampNs;   /**< Timestamp (ns). */
  FrameId_t frameId;      /**< Coordinate frame identifier. */
  uint32_t stateCount{0}; /**< Valid entries of states. */
  std::array<RangerActuatorState_t, QRB_RANGER_ACTUATOR_NUM>
      states{}; /**< Actuator states. */

} RangerActuatorStateArrayDescriptor_t;

inline RangerActuatorStateArrayDescriptor &
RangerActuatorStateArrayDescriptor::operator=(
    const QC::Memory::BufferDescriptor_t &other) noexcept {
  QC::Memory::BufferDescriptor_t::operator=(other);
  this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
  return *this;
}

inline RangerActuatorStateArrayDescriptor &
RangerActuatorStateArrayDescriptor::operator=(
    const RangerActuatorStateArrayDescriptor &other) noexcept {
  if (this != &other) {
    QC::Memory::BufferDescriptor_t::operator=(other);
    this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    this->timestampNs = other.timestampNs;
    this->frameId = other.frameId;
    this->stateCount = other.stateCount;
    this->states = other.states;
  }
  return *this;
}

inline RangerActuatorStateArrayDescriptor &
RangerActuatorStateArrayDescriptor::operator=(
    RangerActuatorStateArrayDescriptor &&other) noexcept {
  // No heap buffer to steal: moving is a copy of the fixed-size members.
  if (this != &other) {
    QC::Memory::BufferDescriptor_t::operator=(std::move(other));
    this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    this->timestampNs = other.timestampNs;
    this->frameId = other.frameId;
    this->stateCount = other.stateCount;
    this->states = other.states;
  }
  return *this;
}

inline RangerActuatorStateArrayDescriptor &
RangerActuatorStateArrayDescriptor::operator=(
    const QC::Memory::QCBufferDescriptorBase_t &other) noexcept {
  if (this != &other) {
    const RangerActuatorStateArrayDescriptor_t *pDesc =
        dynamic_cast<const RangerActuatorStateArrayDescriptor_t *>(&other);
    const QC::Memory::BufferDescriptor_t *pBufDesc =
        dynamic_cast<const QC::Memory::BufferDescriptor_t *>(&other);
    if (nullptr != pDesc) {
      RangerActuatorStateArrayDescriptor::operator=(*pDesc);
    } else if (nullptr != pBufDesc) {
      RangerActuatorStateArrayDescriptor::operator=(*pBufDesc);
    } else {
      QC::Memory::BufferDescriptor_t::operator=(other);
    }
  }
  return *this;
}

/** @} */ // end of RoboticsMemory

} // namespace Agilex
} // namespace Vendor
} // namespace Memory
} // namespace QRB

#endif // QRB_VENDOR_AGILEX_ACTUATOR_STATE_ARRAY_DESCRIPTOR_HPP
