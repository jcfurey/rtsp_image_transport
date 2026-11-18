// SPDX-License-Identifier: Apache-2.0
#include "timing_publisher.h"

#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>

#include <format>
#include <utility>

namespace rtsp_image_transport
{

std::string TimingObservation::json(const std::string& source_id, std::int64_t instance) const
{
    const auto number = [](const auto& value) { return value ? std::to_string(*value) : std::string("null"); };
    return std::format(
        R"({{"schema_version":1,"source_id":"{}","instance":"{}","ingress_id":{},)"
        R"("receipt":{{"utc_ns":{},"monotonic_ns":{}}},"library_presentation_time_ns":{},)"
        R"("codec":"{}","media_clock_rate_hz":{},"rtp_timestamp":{},"rtp_ssrc":{},"rtcp_synchronized":{},)"
        R"("boundary":"completed_access_unit","quality":"unverified_media_clock","measurement_time_ns":null,"uncertainty_ns":null}})",
        source_id, instance, ingress_id, receive_utc_ns, receive_monotonic_ns, presentation_ns, videoCodecName(codec),
        number(clock_rate), number(rtp_timestamp), number(ssrc), rtcp_synchronized);
}

TimingPublisher::TimingPublisher(Publish publish, rclcpp::Logger logger)
    : publish_(std::move(publish)), logger_(std::move(logger)), worker_(&TimingPublisher::run, this)
{
}

TimingPublisher::~TimingPublisher()
{
    {
        std::lock_guard lock{mutex_};
        stopping_ = true;
    }
    ready_.notify_one();
    worker_.join();
}

void TimingPublisher::enqueue(const TimingObservation& observation)
{
    std::lock_guard lock{mutex_};
    queue_[(head_ + size_) % queue_.size()] = observation;
    if (size_ == queue_.size())
        head_ = (head_ + 1) % queue_.size();
    else
    {
        ++size_;
        if (size_ == 1)
            ready_.notify_one();
    }
}

void TimingPublisher::run()
{
    rclcpp::Clock clock{RCL_STEADY_TIME};
    for (;;)
    {
        std::unique_lock lock{mutex_};
        ready_.wait(lock, [this] { return stopping_ || size_ > 0; });
        if (stopping_)
            return;
        const auto observation = queue_[head_];
        head_ = (head_ + 1) % queue_.size();
        --size_;
        lock.unlock();
        try
        {
            publish_(observation);
        }
        catch (const std::exception& e)
        {
            RCLCPP_WARN_THROTTLE(logger_, clock, 5000, "Failed to publish RTSP timing observation: %s", e.what());
        }
    }
}

}  // namespace rtsp_image_transport
