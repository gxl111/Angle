// MESSAGE ACC_CMD support class

#pragma once

namespace mavlink {
namespace rams_msg {
namespace msg {

/**
 * @brief ACC_CMD message
 *
 * Test all field types
 */
struct ACC_CMD : mavlink::Message {
    static constexpr msgid_t MSG_ID = 921;
    static constexpr size_t LENGTH = 1;
    static constexpr size_t MIN_LENGTH = 1;
    static constexpr uint8_t CRC_EXTRA = 44;
    static constexpr auto NAME = "ACC_CMD";


    uint8_t cmd; /*<   */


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
        ss << "  cmd: " << +cmd << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << cmd;                           // offset: 0
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> cmd;                           // offset: 0
    }
};

} // namespace msg
} // namespace rams_msg
} // namespace mavlink
