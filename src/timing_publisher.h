// SPDX-License-Identifier: Apache-2.0
#ifndef RTSP_IMAGE_TRANSPORT_TIMING_PUBLISHER_H_
#define RTSP_IMAGE_TRANSPORT_TIMING_PUBLISHER_H_

#include "video_codec.h"

#include <rclcpp/logger.hpp>

#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace rtsp_image_transport
{

// A snapshot at access-unit completion. The timing queue never owns compressed
// pictures, ROS image buffers or Live555 session objects.
struct TimingObservation
{
    std::uint64_t ingress_id;
    std::int64_t receive_utc_ns, receive_monotonic_ns, presentation_ns;
    VideoCodec codec;
    std::optional<unsigned> clock_rate;
    std::optional<std::uint32_t> rtp_timestamp, ssrc;
    bool rtcp_synchronized;

    std::string json(const std::string& source_id, std::int64_t instance) const;
};

class TimingPublisher
{
public:
    using Publish = std::function<void(const TimingObservation&)>;
    TimingPublisher(Publish publish, rclcpp::Logger logger);
    ~TimingPublisher();
    void enqueue(const TimingObservation& observation);

private:
    void run();
    Publish publish_;
    rclcpp::Logger logger_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::array<TimingObservation, 100> queue_{};
    std::size_t head_ = 0, size_ = 0;
    bool stopping_ = false;
    std::thread worker_;
};

}  // namespace rtsp_image_transport

#endif
