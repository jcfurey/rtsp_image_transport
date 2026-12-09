/****************************************************************************
 *
 * rtsp_image_transport
 * Copyright © 2021-2025 Fraunhofer FKIE
 * Author: Timo Röhling
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ****************************************************************************/
#ifndef RTSP_IMAGE_TRANSPORT_FRAME_DATA_H_
#define RTSP_IMAGE_TRANSPORT_FRAME_DATA_H_

#include <rclcpp/time.hpp>

#include <cstddef>
#include <memory>
#include <cstdint>
#include <optional>

namespace rtsp_image_transport
{

class FrameData
{
public:
    FrameData(const unsigned char* data, std::size_t length,
              const rclcpp::Time& stamp);
    ~FrameData();
    FrameData(const FrameData&) = delete;
    FrameData& operator=(const FrameData&) = delete;
    const unsigned char* data() const
    {
        return data_;
    }
    std::size_t length() const noexcept
    {
        return length_;
    }
    const rclcpp::Time& stamp() const noexcept
    {
        return stamp_;
    }
    void setStamp(const rclcpp::Time& stamp) noexcept
    {
        stamp_ = stamp;
    }
    const rclcpp::Time& presentationStamp() const noexcept { return presentation_stamp_; }
    std::int64_t receiveUtcNs() const noexcept { return receive_utc_ns_; }
    std::int64_t receiveMonotonicNs() const noexcept { return receive_monotonic_ns_; }
    std::optional<std::uint32_t> rtp_timestamp;
    std::optional<std::uint32_t> rtp_ssrc;
    bool rtcp_synchronized = false;
    // A known discarded picture or source discontinuity precedes this unit.
    bool discontinuity = false;

private:
    unsigned char* data_;
    std::size_t length_;
    rclcpp::Time stamp_;
    rclcpp::Time presentation_stamp_;
    std::int64_t receive_utc_ns_;
    std::int64_t receive_monotonic_ns_;
};

using FrameDataPtr = std::shared_ptr<FrameData>;

}  // namespace rtsp_image_transport

#endif
