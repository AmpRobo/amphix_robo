#ifndef AMPHIX_CONTROL_MSGS_DECODE_MSGS_H
#define AMPHIX_CONTROL_MSGS_DECODE_MSGS_H

#include <stdint.h>
#include <vector>
#include <amphix_control_msgs/msg/output_data.hpp>
#include <amphix_control_msgs/msg/status_data.hpp>
#include <amphix_control_msgs/msg/ppr_output_data.hpp>

namespace amphix_control_msgs
{

bool decodeOutputData(const std::vector<uint8_t> & data,
                      amphix_control_msgs::msg::OutputData & output);

bool decodeStatusData(const std::vector<uint8_t> & data,
                      amphix_control_msgs::msg::StatusData & status);

bool decodePPROutputData(const std::vector<uint8_t> & data,
                         amphix_control_msgs::msg::PPROutputData & output);
}

#endif
