// SPDX-License-Identifier: Apache-2.0
#include "callback_gate.h"
#include "init.h"
#include "rtsp_image_transport_export.h"
#include "stream_decoder.h"
#include "topic_parameter.h"
#include "video_access_unit.h"

#include <image_transport/subscriber_plugin.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/create_subscription.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

namespace rtsp_image_transport
{

// Playback is a normal image_transport subscriber, with no RTSP connection.
// A subscriber may join a bag mid-GOP, so wait for independently decodable
// video instead of treating each compressed message as a still image.
class RTSP_IMAGE_TRANSPORT_EXPORT VideoSubscriberPlugin : public image_transport::SubscriberPlugin
{
  public:
    VideoSubscriberPlugin() { global_initialize(); }
    ~VideoSubscriberPlugin() override { shutdown(); }

    std::string getTransportName() const override { return "rtsp_video"; }
    std::string getTopic() const override
    {
        std::lock_guard lock{gate_->mutex};
        return subscription_ ? subscription_->get_topic_name() : std::string();
    }
    std::size_t getNumPublishers() const override
    {
        std::lock_guard lock{gate_->mutex};
        return subscription_ ? subscription_->get_publisher_count() : 0;
    }
    void shutdown() override
    {
        std::lock_guard lock{gate_->mutex};
        gate_->close();
        subscription_.reset();
        decoder_.reset();
        normalizer_.reset();
        last_stamp_.reset();
        codec_ = VideoCodec::Unknown;
    }

  protected:
#if !RTSP_IMAGE_TRANSPORT_USES_NODE_INTERFACES
    void subscribeImpl(rclcpp::Node* node, const std::string& base_topic, const Callback& callback,
                       rmw_qos_profile_t custom_qos, rclcpp::SubscriptionOptions options) override
    {
        setup(node->get_node_parameters_interface(), node->get_node_topics_interface(), node->get_logger(),
              topicParameterBase(*node, base_topic, getTransportName()), base_topic, callback,
              rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(custom_qos), custom_qos), options);
    }
#endif
#if RTSP_IMAGE_TRANSPORT_USES_NODE_INTERFACES
    void subscribeImpl(image_transport::RequiredInterfaces node_interfaces, const std::string& base_topic,
                       const Callback& callback, rclcpp::QoS custom_qos, rclcpp::SubscriptionOptions options) override
    {
        setup(node_interfaces.get_node_parameters_interface(), node_interfaces.get_node_topics_interface(),
              node_interfaces.get_node_logging_interface()->get_logger(),
              topicParameterBase(node_interfaces.get_node_base_interface()->get_namespace(), base_topic,
                                 getTransportName()),
              base_topic, callback, custom_qos, options);
    }
#endif

  private:
    using Message = sensor_msgs::msg::CompressedImage;
    void setup(rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
               rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics, rclcpp::Logger logger,
               const std::string& prefix, const std::string& base_topic, const Callback& callback, rclcpp::QoS qos,
               const rclcpp::SubscriptionOptions& options)
    {
        shutdown();
        gate_ = std::make_shared<CallbackGate>();
        logger_ = logger;
        using rcl_interfaces::msg::ParameterDescriptor;
        auto param = [&](const std::string& name, const rclcpp::ParameterValue& value)
        {
            const std::string full = prefix + "." + name;
            declareParameterIfMissing(parameters, full, value, ParameterDescriptor().set__read_only(true));
            return parameters->get_parameter(full);
        };
        decoder_options_.use_hw_decoder = param("use_hw_decoder", rclcpp::ParameterValue(true)).as_bool();
        decoder_options_.hw_device = param("hw_device", rclcpp::ParameterValue("auto")).as_string();
        decoder_options_.hw_device_path = param("hw_device_path", rclcpp::ParameterValue("")).as_string();
        decoder_options_.decoder = param("decoder", rclcpp::ParameterValue("")).as_string();
        decoder_options_.drop_corrupt_frames = param("drop_corrupt_frames", rclcpp::ParameterValue(false)).as_bool();
        decoder_options_.sws_threads = param("sws_threads", rclcpp::ParameterValue(4)).as_int();
        decoder_options_.low_latency = true;
        // Unlike the latched RTSP URL, encoded video is a volatile stream.
        qos.durability_volatile();
        std::function<void(Message::ConstSharedPtr)> receive_callback =
            gate_->wrap([this, callback](Message::ConstSharedPtr message) { receive(*message, callback); });
        subscription_ = rclcpp::create_subscription<Message>(parameters, topics, base_topic + "/rtsp_video", qos,
                                                             std::move(receive_callback), options);
    }

    void receive(const Message& msg, const Callback& callback)
    {
        std::vector<sensor_msgs::msg::Image::UniquePtr> images;
        try
        {
            const auto codec = compressedVideoCodec(msg.format);
            if (codec == VideoCodec::Unknown || msg.data.empty() || msg.data.size() > VideoAccessUnit::MAX_BYTES)
                return;
            const rclcpp::Time stamp(msg.header.stamp);
            if (codec != codec_ || (last_stamp_ && stamp < *last_stamp_) || frame_id_ != msg.header.frame_id)
            {
                decoder_.reset();
                normalizer_.reset();
                codec_ = codec;
                frame_id_ = msg.header.frame_id;
            }
            last_stamp_ = stamp;
            auto normalized = normalizer_.prepare(codec, msg.data);
            if (!normalized)
                return;
            if (!decoder_)
                decoder_ = std::make_unique<StreamDecoder>(codec, decoder_options_, logger_);
            decoder_->decodeVideo(std::make_shared<FrameData>(normalized->data(), normalized->size(), stamp));
            while (auto image = decoder_->nextFrame())
            {
                image->header.frame_id = frame_id_;
                images.push_back(std::move(image));
            }
        }
        catch (const std::exception& e)
        {
            decoder_.reset();
            normalizer_.discontinuity();
            RCLCPP_WARN_THROTTLE(logger_, clock_, 5000, "Compressed video decode failed: %s", e.what());
        }
        // A user callback may release its subscriber. Do not access plugin
        // members after invoking it; the shared callback gate remains alive.
        auto gate = gate_;
        auto logger = logger_;
        for (auto& image : images)
        {
            if (!gate->active)
                break;
            try
            {
                callback(std::move(image));
            }
            catch (const std::exception& e)
            {
                RCLCPP_ERROR(logger, "Compressed video image callback failed: %s", e.what());
            }
        }
    }

    std::shared_ptr<CallbackGate> gate_ = std::make_shared<CallbackGate>();
    rclcpp::Logger logger_ = rclcpp::get_logger("rtsp_video");
    rclcpp::Clock clock_{RCL_STEADY_TIME};
    StreamDecoder::Options decoder_options_;
    VideoAccessUnit normalizer_;
    std::unique_ptr<StreamDecoder> decoder_;
    VideoCodec codec_ = VideoCodec::Unknown;
    std::optional<rclcpp::Time> last_stamp_;
    std::string frame_id_;
    rclcpp::Subscription<Message>::SharedPtr subscription_;
};

} // namespace rtsp_image_transport

PLUGINLIB_EXPORT_CLASS(rtsp_image_transport::VideoSubscriberPlugin, image_transport::SubscriberPlugin)
