// SPDX-License-Identifier: Apache-2.0
#include "compressed_video_publisher.h"
#include "topic_parameter.h"

#include <rclcpp/create_publisher.hpp>

#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>

namespace rtsp_image_transport
{

CompressedVideoPublisher::CompressedVideoPublisher(rclcpp::Publisher<Message>::SharedPtr publisher,
                                                   rclcpp::Logger logger)
    : CompressedVideoPublisher([publisher](Message&& message) { publisher->publish(std::move(message)); },
                               [publisher]
                               {
                                   return publisher->get_subscription_count() != 0 ||
                                          publisher->get_intra_process_subscription_count() != 0;
                               },
                               std::move(logger))
{
}

CompressedVideoPublisher::CompressedVideoPublisher(Publish publish, Demand demand, rclcpp::Logger logger,
                                                   std::size_t max_frames, std::size_t max_bytes)
    : publish_(std::move(publish)), demand_(std::move(demand)), logger_(std::move(logger)), max_frames_(max_frames),
      max_bytes_(max_bytes), worker_(&CompressedVideoPublisher::run, this)
{
}

CompressedVideoPublisher::~CompressedVideoPublisher()
{
    {
        std::lock_guard lock{mutex_};
        stopping_ = true;
    }
    ready_.notify_one();
    worker_.join();
}

bool CompressedVideoPublisher::hasSubscribers() const { return demand_(); }

void CompressedVideoPublisher::reset()
{
    std::lock_guard lock{mutex_};
    normalizer_.reset();
    ssrc_.reset();
    warned_b_frame_ = false;
    // Already queued pictures belong to the old stream but remain valid
    // recording data. Keep their order, before the new stream's first keyframe.
}

std::size_t CompressedVideoPublisher::dropped() const
{
    std::lock_guard lock{mutex_};
    return dropped_;
}

void CompressedVideoPublisher::enqueue(VideoCodec codec, const FrameDataPtr& frame, const rclcpp::Time& stamp,
                                       const std::string& frame_id)
{
    if (frame)
        enqueueAccessUnit(codec, {frame->data(), frame->length()}, stamp, frame_id, frame->discontinuity,
                          frame->rtp_ssrc);
}

void CompressedVideoPublisher::enqueueNals(VideoCodec codec, const std::vector<FrameDataPtr>& frames,
                                           const rclcpp::Time& stamp, const std::string& frame_id)
{
    if (!compressedVideoFormat(codec))
        return;
    std::vector<uint8_t> annex_b;
    for (const auto& frame : frames)
    {
        if (!frame || frame->length() == 0)
            continue;
        if (VideoAccessUnit::MAX_BYTES - annex_b.size() < 4 ||
            frame->length() > VideoAccessUnit::MAX_BYTES - annex_b.size() - 4)
        {
            reset();
            return;
        }
        annex_b.insert(annex_b.end(), {0, 0, 0, 1});
        annex_b.insert(annex_b.end(), frame->data(), frame->data() + frame->length());
    }
    enqueueAccessUnit(codec, annex_b, stamp, frame_id, false);
}

void CompressedVideoPublisher::enqueueAccessUnit(VideoCodec codec, std::span<const uint8_t> data,
                                                 const rclcpp::Time& stamp, const std::string& frame_id,
                                                 bool discontinuity, std::optional<uint32_t> ssrc)
{
    if (!compressedVideoFormat(codec))
        return;
    const bool demand = hasSubscribers();
    std::lock_guard lock{mutex_};
    if (stopping_)
        return;
    if (ssrc_ && ssrc && ssrc_ != ssrc)
    {
        normalizer_.reset();
        warned_b_frame_ = false;
    }
    ssrc_ = ssrc;
    if (discontinuity || !demand)
        normalizer_.discontinuity();
    if (!demand)
    {
        queue_.clear();
        queued_bytes_ = 0;
    }
    // Normalize even without subscribers: external cameras may announce
    // parameter sets only once. Keep them for the next recording.
    auto normalized = normalizer_.prepare(codec, data);
    if (normalizer_.sawBFrame() && !warned_b_frame_)
    {
        warned_b_frame_ = true;
        RCLCPP_WARN(logger_, "Compressed video requires a stream without B pictures; skipping dependent pictures until "
                             "the next keyframe");
    }
    if (!normalized || !demand)
    {
        if (!demand)
            normalizer_.discontinuity();
        return;
    }
    if (normalized->size() > max_bytes_ || queue_.size() >= max_frames_ ||
        normalized->size() > max_bytes_ - queued_bytes_)
    {
        dropped_ += queue_.size();
        queue_.clear();
        queued_bytes_ = 0;
        normalizer_.discontinuity();
        RCLCPP_WARN(logger_, "Compressed video publication queue overflow (%zu dropped); waiting for a keyframe",
                    dropped_);
        if (!max_frames_ || normalized->size() > max_bytes_ || !isRandomAccessUnit(codec, *normalized))
        {
            ++dropped_;
            return;
        }
        // The current keyframe contains configuration and can restart output.
        normalized = normalizer_.prepare(codec, *normalized);
        if (!normalized || normalized->size() > max_bytes_)
        {
            ++dropped_;
            return;
        }
    }
    Message msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.format = compressedVideoFormat(codec);
    msg.data = std::move(*normalized);
    queued_bytes_ += msg.data.size();
    queue_.push_back(std::move(msg));
    ready_.notify_one();
}

void CompressedVideoPublisher::run()
{
    rclcpp::Clock clock{RCL_STEADY_TIME};
    for (;;)
    {
        std::unique_lock lock{mutex_};
        ready_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
        if (queue_.empty())
            return;
        auto msg = std::move(queue_.front());
        queue_.pop_front();
        queued_bytes_ -= msg.data.size();
        lock.unlock();
        try
        {
            publish_(std::move(msg));
        }
        catch (const std::exception& e)
        {
            RCLCPP_WARN_THROTTLE(logger_, clock, 5000, "Compressed video publish failed: %s", e.what());
            std::lock_guard guard{mutex_};
            dropped_ += queue_.size() + 1;
            queue_.clear();
            queued_bytes_ = 0;
            normalizer_.discontinuity();
        }
    }
}

std::string videoTopicForUrl(const std::string& url_topic)
{
    if (url_topic.ends_with("/rtsp_url"))
        return url_topic.substr(0, url_topic.size() - 4) + "_video";
    return url_topic + "_video";
}

std::unique_ptr<CompressedVideoPublisher>
createVideoMirror(rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
                  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics, const std::string& prefix,
                  const std::string& url_topic, const rclcpp::Logger& logger)
{
    using rcl_interfaces::msg::ParameterDescriptor;
    declareParameterIfMissing(parameters, prefix + ".publish_compressed_video", rclcpp::ParameterValue(false),
                              ParameterDescriptor().set__read_only(true).set__description(
                                  "publish encoded H.264/H.265 access units for recording"));
    declareParameterIfMissing(parameters, prefix + ".compressed_video_topic", rclcpp::ParameterValue(""),
                              ParameterDescriptor().set__read_only(true).set__description(
                                  "compressed video topic (empty = corresponding rtsp_video topic)"));
    declareParameterIfMissing(parameters, prefix + ".compressed_video_reliable", rclcpp::ParameterValue(true),
                              ParameterDescriptor().set__read_only(true).set__description(
                                  "reliable rather than best-effort compressed video QoS"));
    if (!parameters->get_parameter(prefix + ".publish_compressed_video").as_bool())
        return {};
    auto topic = parameters->get_parameter(prefix + ".compressed_video_topic").as_string();
    if (topic.empty())
        topic = videoTopicForUrl(url_topic);
    auto qos = rclcpp::QoS(32).durability_volatile();
    if (parameters->get_parameter(prefix + ".compressed_video_reliable").as_bool())
        qos.reliable();
    else
        qos.best_effort();
    return std::make_unique<CompressedVideoPublisher>(
        rclcpp::create_publisher<CompressedVideoPublisher::Message>(parameters, topics, topic, qos), logger);
}

} // namespace rtsp_image_transport
