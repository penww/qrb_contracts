// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_VENDOR_AGILEX_MOTION_STATE_DESCRIPTOR_HPP
#define QRB_VENDOR_AGILEX_MOTION_STATE_DESCRIPTOR_HPP

#include "QC/Infras/Memory/BufferDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/RangerTypes.hpp"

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
 * @struct RangerMotionStateDescriptor_t
 * @brief Descriptor for the motion mode of an AgileX Ranger robot base.
 *
 * Extends @c QC::Memory::BufferDescriptor_t to carry one motion state report.
 * The layout mirrors the ROS 2 message @c ranger_msgs/MotionState of <a
 * href="https://github.com/agilexrobotics/ranger_ros2">ranger_ros2</a>.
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
 * @param motionMode   A @c RangerMotionMode_e.
 */
typedef struct RangerMotionStateDescriptor
    : public QC::Memory::BufferDescriptor_t {
public:
  RangerMotionStateDescriptor()
      : QC::Memory::BufferDescriptor_t(), timestampNs(0) {
    type = QC::QC_BUFFER_TYPE_CUSTOM_4;
  }

  ~RangerMotionStateDescriptor() override = default;

  RangerMotionStateDescriptor(const RangerMotionStateDescriptor &other) =
      default;
  RangerMotionStateDescriptor(RangerMotionStateDescriptor &&other) = default;

  // Inherit the other assignment overloads of the base class, as qcnode
  // descriptors do.
  using QC::Memory::BufferDescriptor_t::operator=;

  /**
   * @brief Copy-assign from a base @c BufferDescriptor_t.
   *
   * Copies all base-class fields; state fields are left unchanged so the caller
   * can set them afterwards.
   */
  RangerMotionStateDescriptor &
  operator=(const QC::Memory::BufferDescriptor_t &other) noexcept override;

  /** @brief Copy-assign from another @c RangerMotionStateDescriptor_t. */
  RangerMotionStateDescriptor &
  operator=(const RangerMotionStateDescriptor &other) noexcept;

  /** @brief Move-assign from another @c RangerMotionStateDescriptor_t. */
  RangerMotionStateDescriptor &
  operator=(RangerMotionStateDescriptor &&other) noexcept;

  /** @brief Copy-assign from the root @c QCBufferDescriptorBase_t. */
  RangerMotionStateDescriptor &operator=(
      const QC::Memory::QCBufferDescriptorBase_t &other) noexcept override;

  // -------------------------------------------------------------------------
  // Data members
  // -------------------------------------------------------------------------

  uint64_t timestampNs;  /**< Timestamp (ns). */
  FrameId_t frameId;     /**< Coordinate frame identifier. */
  uint8_t motionMode{0}; /**< A RangerMotionMode_e. */

} RangerMotionStateDescriptor_t;

inline RangerMotionStateDescriptor &RangerMotionStateDescriptor::operator=(
    const QC::Memory::BufferDescriptor_t &other) noexcept {
  QC::Memory::BufferDescriptor_t::operator=(other);
  this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
  return *this;
}

inline RangerMotionStateDescriptor &RangerMotionStateDescriptor::operator=(
    const RangerMotionStateDescriptor &other) noexcept {
  if (this != &other) {
    QC::Memory::BufferDescriptor_t::operator=(other);
    this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    this->timestampNs = other.timestampNs;
    this->frameId = other.frameId;
    this->motionMode = other.motionMode;
  }
  return *this;
}

inline RangerMotionStateDescriptor &RangerMotionStateDescriptor::operator=(
    RangerMotionStateDescriptor &&other) noexcept {
  // No heap buffer to steal: moving is a copy of the fixed-size members.
  if (this != &other) {
    QC::Memory::BufferDescriptor_t::operator=(std::move(other));
    this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    this->timestampNs = other.timestampNs;
    this->frameId = other.frameId;
    this->motionMode = other.motionMode;
  }
  return *this;
}

inline RangerMotionStateDescriptor &RangerMotionStateDescriptor::operator=(
    const QC::Memory::QCBufferDescriptorBase_t &other) noexcept {
  if (this != &other) {
    const RangerMotionStateDescriptor_t *pDesc =
        dynamic_cast<const RangerMotionStateDescriptor_t *>(&other);
    const QC::Memory::BufferDescriptor_t *pBufDesc =
        dynamic_cast<const QC::Memory::BufferDescriptor_t *>(&other);
    if (nullptr != pDesc) {
      RangerMotionStateDescriptor::operator=(*pDesc);
    } else if (nullptr != pBufDesc) {
      RangerMotionStateDescriptor::operator=(*pBufDesc);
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

#endif // QRB_VENDOR_AGILEX_MOTION_STATE_DESCRIPTOR_HPP
