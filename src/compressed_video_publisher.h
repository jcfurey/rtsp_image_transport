// SPDX-License-Identifier: Apache-2.0
#ifndef RTSP_IMAGE_TRANSPORT_COMPRESSED_VIDEO_PUBLISHER_H_
#define RTSP_IMAGE_TRANSPORT_COMPRESSED_VIDEO_PUBLISHER_H_

#include "frame_data.h"
#include "video_access_unit.h"

#include <rclcpp/publisher.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/node_interfaces/node_topics_interface.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

namespace rtsp_image_transport
{

// Keep reliable DDS publication off the encoding/Live555 threads. All
// access-unit and queue state is bounded; overflow discards pending pictures
// and waits for a new independently decodable picture.
class CompressedVideoPublisher
{
  public:
    using Message = sensor_msgs::msg::CompressedImage;
    using Publish = std::function<void(Message&&)>;
    using Demand = std::function<bool()>;
    CompressedVideoPublisher(rclcpp::Publisher<Message>::SharedPtr publisher, rclcpp::Logger logger);
    CompressedVideoPublisher(Publish publish, Demand demand, rclcpp::Logger logger, std::size_t max_frames = 120,
                             std::size_t max_bytes = 64u << 20);
    ~CompressedVideoPublisher();
    bool hasSubscribers() const;
    // Record an already assembled Annex B picture (from RTSP).
    void enqueue(VideoCodec codec, const FrameDataPtr& frame, const rclcpp::Time& stamp, const std::string& frame_id);
    // Record the encoder's discrete NAL units before RTSP packetization.
    void enqueueNals(VideoCodec codec, const std::vector<FrameDataPtr>& frames, const rclcpp::Time& stamp,
                     const std::string& frame_id);
    // Called at an encoder/session boundary, before submitting new data.
    void reset();
    std::size_t dropped() const;

  private:
    void enqueueAccessUnit(VideoCodec codec, std::span<const uint8_t> data, const rclcpp::Time& stamp,
                           const std::string& frame_id, bool discontinuity, std::optional<uint32_t> ssrc = {});
    void run();
    Publish publish_;
    Demand demand_;
    rclcpp::Logger logger_;
    const std::size_t max_frames_, max_bytes_;
    mutable std::mutex mutex_;
    std::condition_variable ready_;
    VideoAccessUnit normalizer_;
    std::optional<uint32_t> ssrc_;
    std::deque<Message> queue_;
    std::size_t queued_bytes_ = 0, dropped_ = 0;
    bool stopping_ = false, warned_b_frame_ = false;
    std::thread worker_;
};

// Common startup-only parameters for the optional publisher/subscriber mirror.
std::unique_ptr<CompressedVideoPublisher>
createVideoMirror(rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
                  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics, const std::string& prefix,
                  const std::string& url_topic, const rclcpp::Logger& logger);
std::string videoTopicForUrl(const std::string& url_topic);

} // namespace rtsp_image_transport

#endif
