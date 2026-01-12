#pragma once
// MESSAGE RAMS_STATE PACKING

#define MAVLINK_MSG_ID_RAMS_STATE 923


typedef struct __mavlink_rams_state_t {
 uint8_t state[3]; /*<  time*/
} mavlink_rams_state_t;

#define MAVLINK_MSG_ID_RAMS_STATE_LEN 3
#define MAVLINK_MSG_ID_RAMS_STATE_MIN_LEN 3
#define MAVLINK_MSG_ID_923_LEN 3
#define MAVLINK_MSG_ID_923_MIN_LEN 3

#define MAVLINK_MSG_ID_RAMS_STATE_CRC 160
#define MAVLINK_MSG_ID_923_CRC 160

#define MAVLINK_MSG_RAMS_STATE_FIELD_STATE_LEN 3

#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_RAMS_STATE { \
    923, \
    "RAMS_STATE", \
    1, \
    {  { "state", NULL, MAVLINK_TYPE_UINT8_T, 3, 0, offsetof(mavlink_rams_state_t, state) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_RAMS_STATE { \
    "RAMS_STATE", \
    1, \
    {  { "state", NULL, MAVLINK_TYPE_UINT8_T, 3, 0, offsetof(mavlink_rams_state_t, state) }, \
         } \
}
#endif

/**
 * @brief Pack a rams_state message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param state  time
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_rams_state_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               const uint8_t *state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_RAMS_STATE_LEN];

    _mav_put_uint8_t_array(buf, 0, state, 3);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_RAMS_STATE_LEN);
#else
    mavlink_rams_state_t packet;

    mav_array_memcpy(packet.state, state, sizeof(uint8_t)*3);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_RAMS_STATE_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_RAMS_STATE;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_RAMS_STATE_MIN_LEN, MAVLINK_MSG_ID_RAMS_STATE_LEN, MAVLINK_MSG_ID_RAMS_STATE_CRC);
}

/**
 * @brief Pack a rams_state message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param state  time
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_rams_state_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   const uint8_t *state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_RAMS_STATE_LEN];

    _mav_put_uint8_t_array(buf, 0, state, 3);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_RAMS_STATE_LEN);
#else
    mavlink_rams_state_t packet;

    mav_array_memcpy(packet.state, state, sizeof(uint8_t)*3);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_RAMS_STATE_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_RAMS_STATE;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_RAMS_STATE_MIN_LEN, MAVLINK_MSG_ID_RAMS_STATE_LEN, MAVLINK_MSG_ID_RAMS_STATE_CRC);
}

/**
 * @brief Encode a rams_state struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param rams_state C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_rams_state_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_rams_state_t* rams_state)
{
    return mavlink_msg_rams_state_pack(system_id, component_id, msg, rams_state->state);
}

/**
 * @brief Encode a rams_state struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param rams_state C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_rams_state_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_rams_state_t* rams_state)
{
    return mavlink_msg_rams_state_pack_chan(system_id, component_id, chan, msg, rams_state->state);
}

/**
 * @brief Send a rams_state message
 * @param chan MAVLink channel to send the message
 *
 * @param state  time
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_rams_state_send(mavlink_channel_t chan, const uint8_t *state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_RAMS_STATE_LEN];

    _mav_put_uint8_t_array(buf, 0, state, 3);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_RAMS_STATE, buf, MAVLINK_MSG_ID_RAMS_STATE_MIN_LEN, MAVLINK_MSG_ID_RAMS_STATE_LEN, MAVLINK_MSG_ID_RAMS_STATE_CRC);
#else
    mavlink_rams_state_t packet;

    mav_array_memcpy(packet.state, state, sizeof(uint8_t)*3);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_RAMS_STATE, (const char *)&packet, MAVLINK_MSG_ID_RAMS_STATE_MIN_LEN, MAVLINK_MSG_ID_RAMS_STATE_LEN, MAVLINK_MSG_ID_RAMS_STATE_CRC);
#endif
}

/**
 * @brief Send a rams_state message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_rams_state_send_struct(mavlink_channel_t chan, const mavlink_rams_state_t* rams_state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_rams_state_send(chan, rams_state->state);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_RAMS_STATE, (const char *)rams_state, MAVLINK_MSG_ID_RAMS_STATE_MIN_LEN, MAVLINK_MSG_ID_RAMS_STATE_LEN, MAVLINK_MSG_ID_RAMS_STATE_CRC);
#endif
}

#if MAVLINK_MSG_ID_RAMS_STATE_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This varient of _send() can be used to save stack space by re-using
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_rams_state_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  const uint8_t *state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;

    _mav_put_uint8_t_array(buf, 0, state, 3);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_RAMS_STATE, buf, MAVLINK_MSG_ID_RAMS_STATE_MIN_LEN, MAVLINK_MSG_ID_RAMS_STATE_LEN, MAVLINK_MSG_ID_RAMS_STATE_CRC);
#else
    mavlink_rams_state_t *packet = (mavlink_rams_state_t *)msgbuf;

    mav_array_memcpy(packet->state, state, sizeof(uint8_t)*3);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_RAMS_STATE, (const char *)packet, MAVLINK_MSG_ID_RAMS_STATE_MIN_LEN, MAVLINK_MSG_ID_RAMS_STATE_LEN, MAVLINK_MSG_ID_RAMS_STATE_CRC);
#endif
}
#endif

#endif

// MESSAGE RAMS_STATE UNPACKING


/**
 * @brief Get field state from rams_state message
 *
 * @return  time
 */
static inline uint16_t mavlink_msg_rams_state_get_state(const mavlink_message_t* msg, uint8_t *state)
{
    return _MAV_RETURN_uint8_t_array(msg, state, 3,  0);
}

/**
 * @brief Decode a rams_state message into a struct
 *
 * @param msg The message to decode
 * @param rams_state C-struct to decode the message contents into
 */
static inline void mavlink_msg_rams_state_decode(const mavlink_message_t* msg, mavlink_rams_state_t* rams_state)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_rams_state_get_state(msg, rams_state->state);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_RAMS_STATE_LEN? msg->len : MAVLINK_MSG_ID_RAMS_STATE_LEN;
        memset(rams_state, 0, MAVLINK_MSG_ID_RAMS_STATE_LEN);
    memcpy(rams_state, _MAV_PAYLOAD(msg), len);
#endif
}
