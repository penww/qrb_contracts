// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_BATTERY_STATE_DESCRIPTOR_HPP
#define QRB_BATTERY_STATE_DESCRIPTOR_HPP

#include "QC/Infras/Memory/BufferDescriptor.hpp"
#include "QRB/Memory/Common/Types.hpp"

#include <cstdint>
#include <limits>
#include <utility>

namespace QRB
{
namespace Memory
{

/**
 * @addtogroup RoboticsMemory Robotics Memory Descriptors
 * @{
 */

/** @brief Charging status, matching the POWER_SUPPLY_STATUS_* constants of ROS 2 sensor_msgs/BatteryState. */
typedef enum : uint8_t
{
    QRB_POWER_SUPPLY_STATUS_UNKNOWN = 0,
    QRB_POWER_SUPPLY_STATUS_CHARGING = 1,
    QRB_POWER_SUPPLY_STATUS_DISCHARGING = 2,
    QRB_POWER_SUPPLY_STATUS_NOT_CHARGING = 3,
    QRB_POWER_SUPPLY_STATUS_FULL = 4
} PowerSupplyStatus_e;

/** @brief Battery health, matching the POWER_SUPPLY_HEALTH_* constants of ROS 2 sensor_msgs/BatteryState. */
typedef enum : uint8_t
{
    QRB_POWER_SUPPLY_HEALTH_UNKNOWN = 0,
    QRB_POWER_SUPPLY_HEALTH_GOOD = 1,
    QRB_POWER_SUPPLY_HEALTH_OVERHEAT = 2,
    QRB_POWER_SUPPLY_HEALTH_DEAD = 3,
    QRB_POWER_SUPPLY_HEALTH_OVERVOLTAGE = 4,
    QRB_POWER_SUPPLY_HEALTH_UNSPEC_FAILURE = 5,
    QRB_POWER_SUPPLY_HEALTH_COLD = 6,
    QRB_POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE = 7,
    QRB_POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE = 8
} PowerSupplyHealth_e;

/** @brief Battery chemistry, matching the POWER_SUPPLY_TECHNOLOGY_* constants of ROS 2 sensor_msgs/BatteryState. */
typedef enum : uint8_t
{
    QRB_POWER_SUPPLY_TECHNOLOGY_UNKNOWN = 0,
    QRB_POWER_SUPPLY_TECHNOLOGY_NIMH = 1,
    QRB_POWER_SUPPLY_TECHNOLOGY_LION = 2,
    QRB_POWER_SUPPLY_TECHNOLOGY_LIPO = 3,
    QRB_POWER_SUPPLY_TECHNOLOGY_LIFE = 4,
    QRB_POWER_SUPPLY_TECHNOLOGY_NICD = 5,
    QRB_POWER_SUPPLY_TECHNOLOGY_LIMN = 6,
    QRB_POWER_SUPPLY_TECHNOLOGY_TERNARY = 7,
    QRB_POWER_SUPPLY_TECHNOLOGY_VRLA = 8
} PowerSupplyTechnology_e;

/**
 * @struct BatteryState_t
 * @brief One battery reading, the values of ROS 2 sensor_msgs/BatteryState without the header.
 *
 * The per-cell arrays (@c cell_voltage, @c cell_temperature) and the @c location and
 * @c serial_number strings are dynamic length, so they are left out; they are empty when mapped
 * to ROS. An unmeasured float is NaN, as in ROS 2.
 *
 * @param voltage                Voltage in volts.
 * @param temperature            Temperature in degrees Celsius.
 * @param current                Current in amperes, negative when discharging.
 * @param charge                 Current charge in Ah.
 * @param capacity               Last full capacity in Ah.
 * @param designCapacity         Design capacity in Ah.
 * @param percentage             Charge percentage. ROS 2 defines the range as 0 to 1; check what
 *                               the producer documents.
 * @param powerSupplyStatus      Charging status, a @c PowerSupplyStatus_e.
 * @param powerSupplyHealth      Battery health, a @c PowerSupplyHealth_e.
 * @param powerSupplyTechnology  Battery chemistry, a @c PowerSupplyTechnology_e.
 * @param present                True if the battery is present.
 */
typedef struct BatteryState
{
    float                   voltage{ 0.0f };
    float                   temperature{ std::numeric_limits<float>::quiet_NaN() };
    float                   current{ std::numeric_limits<float>::quiet_NaN() };
    float                   charge{ std::numeric_limits<float>::quiet_NaN() };
    float                   capacity{ std::numeric_limits<float>::quiet_NaN() };
    float                   designCapacity{ std::numeric_limits<float>::quiet_NaN() };
    float                   percentage{ std::numeric_limits<float>::quiet_NaN() };
    PowerSupplyStatus_e     powerSupplyStatus{ QRB_POWER_SUPPLY_STATUS_UNKNOWN };
    PowerSupplyHealth_e     powerSupplyHealth{ QRB_POWER_SUPPLY_HEALTH_UNKNOWN };
    PowerSupplyTechnology_e powerSupplyTechnology{ QRB_POWER_SUPPLY_TECHNOLOGY_UNKNOWN };
    bool                    present{ false };
} BatteryState_t;

/**
 * @struct BatteryStateDescriptor_t
 * @brief Descriptor for the state of a battery.
 *
 * Extends @c QC::Memory::BufferDescriptor_t to carry one battery state reading, a
 * @c BatteryState_t with a header. The layout mirrors ROS 2 @c sensor_msgs/BatteryState.
 *
 * Inherited Members from QC::Memory::BufferDescriptor_t:
 * @param name          Human-readable buffer name.
 * @param pBuf          Virtual address of the DMA buffer (unused, the values are inline).
 * @param size          Total allocated size of the DMA buffer (bytes).
 * @param type          Buffer type tag (@c QC_BUFFER_TYPE_CUSTOM_4, shared with the other
 *                      descriptors without a tag of their own, tell them apart by C++ type).
 * @param alignment     Alignment of the buffer.
 * @param cache         Cache attributes.
 * @param allocatorType Allocator used to allocate the buffer.
 * @param dmaHandle     DMA handle of the buffer.
 * @param pid           Process ID of the allocating process.
 * @param validSize     Number of bytes of valid data currently stored.
 * @param offset        Byte offset of the valid data within the DMA buffer.
 * @param id            User-assigned identifier to distinguish the buffer.
 *
 * New Members:
 * @param timestampNs            Acquisition timestamp in nanoseconds, matching ROS 2
 *                               std_msgs/Header.stamp.
 * @param frameId                Coordinate frame, matching ROS 2 std_msgs/Header.frame_id.
 * @param state                  The reading.
 *
 * @note The descriptor has no dynamic length member, so copying it never allocates, as required
 * for buffer descriptors.
 */
typedef struct BatteryStateDescriptor : public QC::Memory::BufferDescriptor_t
{
public:
    BatteryStateDescriptor() : QC::Memory::BufferDescriptor_t(), timestampNs( 0 )
    {
        type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    }

    ~BatteryStateDescriptor() override = default;

    BatteryStateDescriptor( const BatteryStateDescriptor &other ) = default;
    BatteryStateDescriptor( BatteryStateDescriptor &&other ) = default;

    // Inherit the other assignment overloads of the base class, as qcnode descriptors do.
    using QC::Memory::BufferDescriptor_t::operator=;

    /**
     * @brief Copy-assign from a base @c BufferDescriptor_t.
     *
     * Copies all base-class fields; battery-specific fields are left
     * unchanged so the caller can set them afterwards.
     */
    BatteryStateDescriptor &operator=( const QC::Memory::BufferDescriptor_t &other ) noexcept override;

    /**
     * @brief Copy-assign from another @c BatteryStateDescriptor_t.
     */
    BatteryStateDescriptor &operator=( const BatteryStateDescriptor &other ) noexcept;

    /**
     * @brief Move-assign from another @c BatteryStateDescriptor_t.
     */
    BatteryStateDescriptor &operator=( BatteryStateDescriptor &&other ) noexcept;

    /**
     * @brief Copy-assign from the root @c QCBufferDescriptorBase_t.
     */
    BatteryStateDescriptor &operator=( const QC::Memory::QCBufferDescriptorBase_t &other ) noexcept override;

    // -------------------------------------------------------------------------
    // Data members
    // -------------------------------------------------------------------------

    uint64_t                timestampNs;   /**< Acquisition timestamp (ns). */
    FrameId_t               frameId;       /**< Coordinate frame identifier. */
    BatteryState_t          state;         /**< The reading. */

} BatteryStateDescriptor_t;

inline BatteryStateDescriptor &BatteryStateDescriptor::operator=( const QC::Memory::BufferDescriptor_t &other ) noexcept
{
    QC::Memory::BufferDescriptor_t::operator=( other );
    this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    return *this;
}

inline BatteryStateDescriptor &BatteryStateDescriptor::operator=( const BatteryStateDescriptor &other ) noexcept
{
    if ( this != &other )
    {
        QC::Memory::BufferDescriptor_t::operator=( other );
        this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
        this->timestampNs = other.timestampNs;
        this->frameId = other.frameId;
        this->state = other.state;
    }
    return *this;
}

inline BatteryStateDescriptor &BatteryStateDescriptor::operator=( BatteryStateDescriptor &&other ) noexcept
{
    // No heap buffer to steal: moving is a copy of the fixed-size members.
    if ( this != &other )
    {
        QC::Memory::BufferDescriptor_t::operator=( std::move( other ) );
        this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
        this->timestampNs = other.timestampNs;
        this->frameId = other.frameId;
        this->state = other.state;
    }
    return *this;
}

inline BatteryStateDescriptor &BatteryStateDescriptor::operator=( const QC::Memory::QCBufferDescriptorBase_t &other ) noexcept
{
    if ( this != &other )
    {
        const BatteryStateDescriptor_t *pDesc = dynamic_cast<const BatteryStateDescriptor_t *>( &other );
        const QC::Memory::BufferDescriptor_t *pBufDesc =
                dynamic_cast<const QC::Memory::BufferDescriptor_t *>( &other );
        if ( nullptr != pDesc )
        {
            BatteryStateDescriptor::operator=( *pDesc );
        }
        else if ( nullptr != pBufDesc )
        {
            BatteryStateDescriptor::operator=( *pBufDesc );
        }
        else
        {
            QC::Memory::BufferDescriptor_t::operator=( other );
        }
    }
    return *this;
}

/** @} */  // end of RoboticsMemory

}   // namespace Memory
}   // namespace QRB

#endif   // QRB_BATTERY_STATE_DESCRIPTOR_HPP
