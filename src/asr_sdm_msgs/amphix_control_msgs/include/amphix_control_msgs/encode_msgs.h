#ifndef AMPHIX_CONTROL_MSGS_ENCODE_MSGS_H
#define AMPHIX_CONTROL_MSGS_ENCODE_MSGS_H

#include <stdint.h>
#include <vector>
#include <amphix_control_msgs/msg/so3_command.hpp>
#include <amphix_control_msgs/msg/trpy_command.hpp>
#include <amphix_control_msgs/msg/gains.hpp>

namespace amphix_control_msgs
{

void encodeSO3Command(const amphix_control_msgs::msg::SO3Command & so3_command,
                      std::vector<uint8_t> & output);
void encodeTRPYCommand(const amphix_control_msgs::msg::TRPYCommand & trpy_command,
                       std::vector<uint8_t> & output);

void encodePPRGains(const amphix_control_msgs::msg::Gains & gains,
                    std::vector<uint8_t> & output);
}

#endif
