// MESSAGE RAMS_STATE support class

#pragma once

namespace mavlink {
namespace rams_msg {
namespace msg {

/**
 * @brief RAMS_STATE message
 *
 * Test all field types
 */
struct RAMS_STATE : mavlink::Message {
    static constexpr msgid_t MSG_ID = 923;
    static constexpr size_t LENGTH = 3;
    static constexpr size_t MIN_LENGTH = 3;
    static constexpr uint8_t CRC_EXTRA = 160;
    static constexpr auto NAME = "RAMS_STATE";


    std::array<uint8_t, 3> state; /*<  time */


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
        ss << "  state: [" << to_string(state) << "]" << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << state;                         // offset: 0
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> state;                         // offset: 0
    }
};

} // namespace msg
} // namespace rams_msg
} // namespace mavlink
