#pragma once
// MESSAGE ACC_CALIB PACKING

#define MAVLINK_MSG_ID_ACC_CALIB 920


typedef struct __mavlink_acc_calib_t {
 double time; /*<  time*/
 double mis_mat[9]; /*<  Misalignment matrix*/
 double scale_mat[9]; /*<  Scale matrix*/
 double bias_vec[3]; /*<  Bias vector*/
} mavlink_acc_calib_t;

#define MAVLINK_MSG_ID_ACC_CALIB_LEN 176
#define MAVLINK_MSG_ID_ACC_CALIB_MIN_LEN 176
#define MAVLINK_MSG_ID_920_LEN 176
#define MAVLINK_MSG_ID_920_MIN_LEN 176

#define MAVLINK_MSG_ID_ACC_CALIB_CRC 229
#define MAVLINK_MSG_ID_920_CRC 229

#define MAVLINK_MSG_ACC_CALIB_FIELD_MIS_MAT_LEN 9
#define MAVLINK_MSG_ACC_CALIB_FIELD_SCALE_MAT_LEN 9
#define MAVLINK_MSG_ACC_CALIB_FIELD_BIAS_VEC_LEN 3

#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_ACC_CALIB { \
    920, \
    "ACC_CALIB", \
    4, \
    {  { "time", NULL, MAVLINK_TYPE_DOUBLE, 0, 0, offsetof(mavlink_acc_calib_t, time) }, \
         { "mis_mat", NULL, MAVLINK_TYPE_DOUBLE, 9, 8, offsetof(mavlink_acc_calib_t, mis_mat) }, \
         { "scale_mat", NULL, MAVLINK_TYPE_DOUBLE, 9, 80, offsetof(mavlink_acc_calib_t, scale_mat) }, \
         { "bias_vec", NULL, MAVLINK_TYPE_DOUBLE, 3, 152, offsetof(mavlink_acc_calib_t, bias_vec) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_ACC_CALIB { \
    "ACC_CALIB", \
    4, \
    {  { "time", NULL, MAVLINK_TYPE_DOUBLE, 0, 0, offsetof(mavlink_acc_calib_t, time) }, \
         { "mis_mat", NULL, MAVLINK_TYPE_DOUBLE, 9, 8, offsetof(mavlink_acc_calib_t, mis_mat) }, \
         { "scale_mat", NULL, MAVLINK_TYPE_DOUBLE, 9, 80, offsetof(mavlink_acc_calib_t, scale_mat) }, \
         { "bias_vec", NULL, MAVLINK_TYPE_DOUBLE, 3, 152, offsetof(mavlink_acc_calib_t, bias_vec) }, \
         } \
}
#endif

/**
 * @brief Pack a acc_calib message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time  time
 * @param mis_mat  Misalignment matrix
 * @param scale_mat  Scale matrix
 * @param bias_vec  Bias vector
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_acc_calib_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               double time, const double *mis_mat, const double *scale_mat, const double *bias_vec)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_ACC_CALIB_LEN];
    _mav_put_double(buf, 0, time);
    _mav_put_double_array(buf, 8, mis_mat, 9);
    _mav_put_double_array(buf, 80, scale_mat, 9);
    _mav_put_double_array(buf, 152, bias_vec, 3);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_ACC_CALIB_LEN);
#else
    mavlink_acc_calib_t packet;
    packet.time = time;
    mav_array_memcpy(packet.mis_mat, mis_mat, sizeof(double)*9);
    mav_array_memcpy(packet.scale_mat, scale_mat, sizeof(double)*9);
    mav_array_memcpy(packet.bias_vec, bias_vec, sizeof(double)*3);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_ACC_CALIB_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_ACC_CALIB;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_ACC_CALIB_MIN_LEN, MAVLINK_MSG_ID_ACC_CALIB_LEN, MAVLINK_MSG_ID_ACC_CALIB_CRC);
}

/**
 * @brief Pack a acc_calib message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time  time
 * @param mis_mat  Misalignment matrix
 * @param scale_mat  Scale matrix
 * @param bias_vec  Bias vector
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_acc_calib_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   double time,const double *mis_mat,const double *scale_mat,const double *bias_vec)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_ACC_CALIB_LEN];
    _mav_put_double(buf, 0, time);
    _mav_put_double_array(buf, 8, mis_mat, 9);
    _mav_put_double_array(buf, 80, scale_mat, 9);
    _mav_put_double_array(buf, 152, bias_vec, 3);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_ACC_CALIB_LEN);
#else
    mavlink_acc_calib_t packet;
    packet.time = time;
    mav_array_memcpy(packet.mis_mat, mis_mat, sizeof(double)*9);
    mav_array_memcpy(packet.scale_mat, scale_mat, sizeof(double)*9);
    mav_array_memcpy(packet.bias_vec, bias_vec, sizeof(double)*3);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_ACC_CALIB_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_ACC_CALIB;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_ACC_CALIB_MIN_LEN, MAVLINK_MSG_ID_ACC_CALIB_LEN, MAVLINK_MSG_ID_ACC_CALIB_CRC);
}

/**
 * @brief Encode a acc_calib struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param acc_calib C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_acc_calib_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_acc_calib_t* acc_calib)
{
    return mavlink_msg_acc_calib_pack(system_id, component_id, msg, acc_calib->time, acc_calib->mis_mat, acc_calib->scale_mat, acc_calib->bias_vec);
}

/**
 * @brief Encode a acc_calib struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param acc_calib C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_acc_calib_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_acc_calib_t* acc_calib)
{
    return mavlink_msg_acc_calib_pack_chan(system_id, component_id, chan, msg, acc_calib->time, acc_calib->mis_mat, acc_calib->scale_mat, acc_calib->bias_vec);
}

/**
 * @brief Send a acc_calib message
 * @param chan MAVLink channel to send the message
 *
 * @param time  time
 * @param mis_mat  Misalignment matrix
 * @param scale_mat  Scale matrix
 * @param bias_vec  Bias vector
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_acc_calib_send(mavlink_channel_t chan, double time, const double *mis_mat, const double *scale_mat, const double *bias_vec)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_ACC_CALIB_LEN];
    _mav_put_double(buf, 0, time);
    _mav_put_double_array(buf, 8, mis_mat, 9);
    _mav_put_double_array(buf, 80, scale_mat, 9);
    _mav_put_double_array(buf, 152, bias_vec, 3);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ACC_CALIB, buf, MAVLINK_MSG_ID_ACC_CALIB_MIN_LEN, MAVLINK_MSG_ID_ACC_CALIB_LEN, MAVLINK_MSG_ID_ACC_CALIB_CRC);
#else
    mavlink_acc_calib_t packet;
    packet.time = time;
    mav_array_memcpy(packet.mis_mat, mis_mat, sizeof(double)*9);
    mav_array_memcpy(packet.scale_mat, scale_mat, sizeof(double)*9);
    mav_array_memcpy(packet.bias_vec, bias_vec, sizeof(double)*3);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ACC_CALIB, (const char *)&packet, MAVLINK_MSG_ID_ACC_CALIB_MIN_LEN, MAVLINK_MSG_ID_ACC_CALIB_LEN, MAVLINK_MSG_ID_ACC_CALIB_CRC);
#endif
}

/**
 * @brief Send a acc_calib message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_acc_calib_send_struct(mavlink_channel_t chan, const mavlink_acc_calib_t* acc_calib)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_acc_calib_send(chan, acc_calib->time, acc_calib->mis_mat, acc_calib->scale_mat, acc_calib->bias_vec);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ACC_CALIB, (const char *)acc_calib, MAVLINK_MSG_ID_ACC_CALIB_MIN_LEN, MAVLINK_MSG_ID_ACC_CALIB_LEN, MAVLINK_MSG_ID_ACC_CALIB_CRC);
#endif
}

#if MAVLINK_MSG_ID_ACC_CALIB_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This varient of _send() can be used to save stack space by re-using
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_acc_calib_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  double time, const double *mis_mat, const double *scale_mat, const double *bias_vec)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_double(buf, 0, time);
    _mav_put_double_array(buf, 8, mis_mat, 9);
    _mav_put_double_array(buf, 80, scale_mat, 9);
    _mav_put_double_array(buf, 152, bias_vec, 3);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ACC_CALIB, buf, MAVLINK_MSG_ID_ACC_CALIB_MIN_LEN, MAVLINK_MSG_ID_ACC_CALIB_LEN, MAVLINK_MSG_ID_ACC_CALIB_CRC);
#else
    mavlink_acc_calib_t *packet = (mavlink_acc_calib_t *)msgbuf;
    packet->time = time;
    mav_array_memcpy(packet->mis_mat, mis_mat, sizeof(double)*9);
    mav_array_memcpy(packet->scale_mat, scale_mat, sizeof(double)*9);
    mav_array_memcpy(packet->bias_vec, bias_vec, sizeof(double)*3);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ACC_CALIB, (const char *)packet, MAVLINK_MSG_ID_ACC_CALIB_MIN_LEN, MAVLINK_MSG_ID_ACC_CALIB_LEN, MAVLINK_MSG_ID_ACC_CALIB_CRC);
#endif
}
#endif

#endif

// MESSAGE ACC_CALIB UNPACKING


/**
 * @brief Get field time from acc_calib message
 *
 * @return  time
 */
static inline double mavlink_msg_acc_calib_get_time(const mavlink_message_t* msg)
{
    return _MAV_RETURN_double(msg,  0);
}

/**
 * @brief Get field mis_mat from acc_calib message
 *
 * @return  Misalignment matrix
 */
static inline uint16_t mavlink_msg_acc_calib_get_mis_mat(const mavlink_message_t* msg, double *mis_mat)
{
    return _MAV_RETURN_double_array(msg, mis_mat, 9,  8);
}

/**
 * @brief Get field scale_mat from acc_calib message
 *
 * @return  Scale matrix
 */
static inline uint16_t mavlink_msg_acc_calib_get_scale_mat(const mavlink_message_t* msg, double *scale_mat)
{
    return _MAV_RETURN_double_array(msg, scale_mat, 9,  80);
}

/**
 * @brief Get field bias_vec from acc_calib message
 *
 * @return  Bias vector
 */
static inline uint16_t mavlink_msg_acc_calib_get_bias_vec(const mavlink_message_t* msg, double *bias_vec)
{
    return _MAV_RETURN_double_array(msg, bias_vec, 3,  152);
}

/**
 * @brief Decode a acc_calib message into a struct
 *
 * @param msg The message to decode
 * @param acc_calib C-struct to decode the message contents into
 */
static inline void mavlink_msg_acc_calib_decode(const mavlink_message_t* msg, mavlink_acc_calib_t* acc_calib)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    acc_calib->time = mavlink_msg_acc_calib_get_time(msg);
    mavlink_msg_acc_calib_get_mis_mat(msg, acc_calib->mis_mat);
    mavlink_msg_acc_calib_get_scale_mat(msg, acc_calib->scale_mat);
    mavlink_msg_acc_calib_get_bias_vec(msg, acc_calib->bias_vec);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_ACC_CALIB_LEN? msg->len : MAVLINK_MSG_ID_ACC_CALIB_LEN;
        memset(acc_calib, 0, MAVLINK_MSG_ID_ACC_CALIB_LEN);
    memcpy(acc_calib, _MAV_PAYLOAD(msg), len);
#endif
}
