/** @file
 *	@brief MAVLink comm protocol generated from rams_msg.xml
 *	@see http://mavlink.org
 */

#pragma once

#include <array>
#include <cstdint>
#include <sstream>

#ifndef MAVLINK_STX
#define MAVLINK_STX 253
#endif

#include "../message.hpp"

namespace mavlink {
namespace rams_msg {

/**
 * Array of msg_entry needed for @p mavlink_parse_char() (trought @p mavlink_get_msg_entry())
 */
constexpr std::array<mavlink_msg_entry_t, 5> MESSAGE_ENTRIES {{ {919, 106, 32, 32, 0, 0, 0}, {920, 229, 176, 176, 0, 0, 0}, {921, 44, 1, 1, 0, 0, 0}, {922, 77, 16, 16, 0, 0, 0}, {923, 160, 3, 3, 0, 0, 0} }};

//! MAVLINK VERSION
constexpr auto MAVLINK_VERSION = 3;


// ENUM DEFINITIONS


/** @brief  */
enum class CMD : uint8_t
{
    START_TX=0, /* Start transferring data | */
    STOP_TX=1, /* Stop transferring data | */
    GET_CALIB=2, /* Get calibration data | */
    SAVE_CALIB=3, /* Save calibration data | */
    CAL_ROT_AXIS=4, /* Start calculating the axis of rotation | */
    SET_ZERO_POINT=5, /* Set zero point | */
    CHANGE_MSG_MODE=6, /* change msg tx mode | */
    CHANGE_MEASURE_MODE=7, /* change measure mode | */
};

//! CMD ENUM_END
constexpr auto CMD_ENUM_END = 8;

/** @brief  */
enum class STATE : uint8_t
{
    MOVING=10, /* Start transferring data | */
    STATION=11, /* Stop transferring data | */
    ROT_AXIS_NO=12, /* Get calibration data | */
    R_AXIS_CAL_IS_START=13, /* Save calibration data | */
    R_AXIS_GET_ONE=14, /* Start calculating the axis of rotation | */
    R_AXIS_GET_TWO=15, /* Set zero point | */
    R_AXIS_GET_THREE=16, /* Set zero point | */
    Z_POINT_NOT_SET=17, /* Set zero point | */
    R_AXIS_SUCCESS=18, /* Set zero point | */
};

//! STATE ENUM_END
constexpr auto STATE_ENUM_END = 19;


} // namespace rams_msg
} // namespace mavlink

// MESSAGE DEFINITIONS
#include "./mavlink_msg_acc_data.hpp"
#include "./mavlink_msg_acc_calib.hpp"
#include "./mavlink_msg_acc_cmd.hpp"
#include "./mavlink_msg_angle_data.hpp"
#include "./mavlink_msg_rams_state.hpp"

// base include

