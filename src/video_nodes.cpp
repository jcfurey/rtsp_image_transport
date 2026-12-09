// SPDX-License-Identifier: Apache-2.0
#include "callback_gate.h"
#include "compressed_video_publisher.h"
#include "init.h"
#include "reconnect_policy.h"
#include "stream_client.h"
#include "timing_publisher.h"
#include "video_access_unit.h"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <cmath>

namespace rtsp_image_transport
{
using namespace std::chrono_literals;

namespace
{
rcl_interfaces::msg::ParameterDescriptor startupParameter(const std::string& description)
{
    return rcl_interfaces::msg::ParameterDescriptor().set__read_only(true).set__description(description);
}

std::chrono::milliseconds secondsParameter(rclcpp::Node& node, const std::string& name, double default_value)
{
    const double value = node.declare_parameter(name, default_value, startupParameter("seconds"));
    if (!std::isfinite(value) || value < 0 || value > 600)
        throw std::invalid_argument(name + " must be between 0 and 600 seconds");
    return std::chrono::milliseconds(static_cast<long long>(1000 * value));
}
} // namespace

// Receives compressed pictures without creating a decoder or subscribing to
// raw images. The URL is reliable/transient-local, just as in the RTSP plugin.
class RtspToVideo : public rclcpp::Node
{
  public:
    explicit RtspToVideo(const rclcpp::NodeOptions& options) : Node("rtsp_to_video", options)
    {
        global_initialize();
        tcp_ = declare_parameter("rtp_over_tcp", true, startupParameter("use interleaved TCP for recording"));
        auto index = declare_parameter("video_subsession", 0, startupParameter("zero-based video subsession"));
        auto buffer =
            declare_parameter("rtp_buffer_size", int(DEFAULT_RTP_BUFFER_SIZE), startupParameter("UDP receive bytes"));
        auto reorder =
            declare_parameter("rtp_reorder_window_us", -1, startupParameter("UDP reorder window (-1 = default)"));
        timestamp_source_ =
            declare_parameter("timestamp_source", 2, startupParameter("0 sender, 1 receiver, 2 automatic"));
        frame_id_ = declare_parameter("frame_id", std::string(), startupParameter("camera optical frame"));
        auto policy =
            declare_parameter("reconnect_policy", 3, startupParameter("0 never, 1 timeouts, 2 failures, 3 always"));
        if (index < 0 || index > 31 || buffer < 0 || buffer > (64 << 20) || reorder < -1 || timestamp_source_ < 0 ||
            timestamp_source_ > 2 || policy < 0 || policy > 3)
            throw std::invalid_argument("invalid RTSP recording parameter");
        index_ = index;
        buffer_ = buffer;
        if (reorder >= 0)
            reorder_ = static_cast<unsigned>(reorder);
        policy_ = static_cast<ReconnectPolicy>(policy);
        timeout_ = secondsParameter(*this, "timeout", 2.0);
        minwait_ = std::max(1ms, secondsParameter(*this, "reconnect_minwait", 0.1));
        maxwait_ = std::max(minwait_, secondsParameter(*this, "reconnect_maxwait", 30.0));
        cooldown_ = minwait_;
        keep_connected_ =
            declare_parameter("keep_connected", false, startupParameter("receive even without ROS readers"));

        auto qos = rclcpp::QoS(32).durability_volatile();
        if (declare_parameter("reliable", true, startupParameter("reliable video publication")))
            qos.reliable();
        else
            qos.best_effort();
        auto publisher = create_publisher<CompressedVideoPublisher::Message>("out/rtsp_video", qos);
        video_ = std::make_unique<CompressedVideoPublisher>(publisher, get_logger());
        timing_output_ = create_publisher<std_msgs::msg::String>("out/timing", 100);
        url_subscription_ = create_subscription<std_msgs::msg::String>(
            "in/rtsp", rclcpp::QoS(1).reliable().transient_local(),
            std::function<void(std_msgs::msg::String::ConstSharedPtr)>(gate_->wrap(
                [this](std_msgs::msg::String::ConstSharedPtr msg)
                {
                    if (url_ == msg->data)
                        return;
                    disconnect();
                    url_ = msg->data;
                    retry_ = true;
                    cooldown_ = minwait_;
                    next_attempt_ = {};
                    tick();
                })));
        const auto source = std::string(url_subscription_->get_topic_name());
        const auto instance = std::chrono::steady_clock::now().time_since_epoch().count();
        timing_ = std::make_unique<TimingPublisher>(
            [pub = timing_output_, source, instance](const TimingObservation& observation)
            {
                if (pub->get_subscription_count() == 0)
                    return;
                std_msgs::msg::String msg;
                msg.data = observation.json(source, instance);
                pub->publish(msg);
            },
            get_logger());
        // Low-frequency demand/retry checks only; frame delivery never polls.
        timer_ = create_wall_timer(50ms, std::function<void()>(gate_->wrap([this] { tick(); })));
    }

    ~RtspToVideo() override
    {
        gate_->close();
        timer_->cancel();
        disconnect();
        video_.reset();
        timing_.reset();
    }

  private:
    enum End
    {
        None,
        Timeout,
        Failure,
        Finished
    };
    void disconnect()
    {
        if (client_)
        {
            client_->disconnect(); // callback barrier
            client_.reset();
        }
        video_->reset();
        end_.store(None);
        progress_.store(false);
    }

    void tick()
    {
        const bool demand =
            keep_connected_ || video_->hasSubscribers() || timing_output_->get_subscription_count() != 0;
        if (!demand || url_.empty())
        {
            if (client_)
                disconnect();
            retry_ = true;
            next_attempt_ = {};
            cooldown_ = minwait_;
            return;
        }
        if (progress_.exchange(false))
            cooldown_ = minwait_;
        if (const auto reason = end_.exchange(None); reason != None)
        {
            disconnect();
            retry_ = reason == Timeout   ? reconnectAfterTimeout(policy_)
                     : reason == Failure ? reconnectAfterFailure(policy_)
                                         : reconnectAfterNormalEnd(policy_);
            next_attempt_ = std::chrono::steady_clock::now() + cooldown_;
            cooldown_ = nextReconnectCooldown(cooldown_, maxwait_);
            RCLCPP_WARN(get_logger(), "RTSP recording session ended (%s); %s",
                        reason == Timeout   ? "timeout"
                        : reason == Failure ? "failure"
                                            : "end of stream",
                        retry_ ? "retrying" : "retries disabled");
        }
        if (client_ || !retry_ || std::chrono::steady_clock::now() < next_attempt_)
            return;
        try
        {
            client_ = StreamClient::create(get_name(), url_, get_logger());
            client_->setRtpOverTcp(tcp_);
            client_->setVideoSubsession(index_);
            client_->setRtpBufferSize(buffer_);
            client_->setRtpReorderWindowUs(reorder_);
            client_->setSessionTimeout(timeout_);
            client_->setSessionTimeoutHandler([this] { end_.store(Timeout); });
            client_->setSessionFailedHandler([this](int code, const std::string&)
                                             { end_.store(code == 408 ? Timeout : Failure); });
            client_->setSessionFinishedHandler([this] { end_.store(Finished); });
            client_->setSubsessionStartedHandler(
                [this](VideoCodec codec, MediaSubsession*)
                {
                    video_->reset();
                    if (!compressedVideoFormat(codec))
                        RCLCPP_WARN(get_logger(), "Recording does not support %s; select an H.264 or H.265 subsession",
                                    videoCodecName(codec).c_str());
                });
            client_->setReceiveStreamDataHandler(
                [this](VideoCodec codec, MediaSubsession* subsession, const FrameDataPtr& data)
                {
                    try
                    {
                        progress_.store(true);
                        const bool receive_time =
                            timestamp_source_ == 1 ||
                            (timestamp_source_ == 2 && get_clock()->get_clock_type() == RCL_ROS_TIME &&
                             get_clock()->ros_time_is_active());
                        const auto stamp = receive_time ? get_clock()->now() : data->presentationStamp();
                        video_->enqueue(codec, data, stamp, frame_id_);
                        timing_->enqueue(
                            {ingress_id_++, data->receiveUtcNs(), data->receiveMonotonicNs(),
                             data->presentationStamp().nanoseconds(), codec,
                             subsession ? std::optional{subsession->rtpTimestampFrequency()} : std::nullopt,
                             data->rtp_timestamp, data->rtp_ssrc, data->rtcp_synchronized});
                    }
                    catch (const std::exception& e)
                    {
                        video_->reset();
                        RCLCPP_WARN(get_logger(), "RTSP recording enqueue failed: %s", e.what());
                    }
                });
            client_->connect();
        }
        catch (const std::exception&)
        {
            end_.store(Failure);
        }
    }

    std::shared_ptr<CallbackGate> gate_ = std::make_shared<CallbackGate>();
    std::shared_ptr<StreamClient> client_;
    std::unique_ptr<CompressedVideoPublisher> video_;
    std::unique_ptr<TimingPublisher> timing_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr timing_output_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr url_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::string url_, frame_id_;
    ReconnectPolicy policy_;
    bool tcp_, keep_connected_, retry_ = true;
    unsigned index_, buffer_;
    std::optional<unsigned> reorder_;
    int timestamp_source_;
    std::chrono::milliseconds timeout_, minwait_, maxwait_, cooldown_;
    std::chrono::steady_clock::time_point next_attempt_{};
    std::atomic<End> end_{None};
    std::atomic<bool> progress_{false};
    std::uint64_t ingress_id_ = 0; // only accessed on Live555 thread
};

} // namespace rtsp_image_transport

RCLCPP_COMPONENTS_REGISTER_NODE(rtsp_image_transport::RtspToVideo)
