// MESSAGE ANGLE_DATA support class

#pragma once

namespace mavlink {
namespace rams_msg {
namespace msg {

/**
 * @brief ANGLE_DATA message
 *
 * Test all field types
 */
struct ANGLE_DATA : mavlink::Message {
    static constexpr msgid_t MSG_ID = 922;
    static constexpr size_t LENGTH = 16;
    static constexpr size_t MIN_LENGTH = 16;
    static constexpr uint8_t CRC_EXTRA = 77;
    static constexpr auto NAME = "ANGLE_DATA";


    double time; /*<  time */
    double angle; /*<  angle */


    inline std::string get_name(void) const override
    {
            return NAME;
    }

    inline Info get_message_info(void) const override
    {
            return { MSG_ID, LENGTH, MIN_LENGTH, CRC_EXTRA };
    }

    inline std::string to_yaml(void) const override
    {
        std::stringstream ss;

        ss << NAME << ":" << std::endl;
        ss << "  time: " << time << std::endl;
        ss << "  angle: " << angle << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << time;                          // offset: 0
        map << angle;                         // offset: 8
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> time;                          // offset: 0
        map >> angle;                         // offset: 8
    }
};

} // namespace msg
} // namespace rams_msg
} // namespace mavlink
