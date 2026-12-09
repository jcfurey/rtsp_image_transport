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
#include "subscriber_plugin.h"

#include "init.h"
#include "compressed_video_publisher.h"
#include "reconnect_policy.h"
#include "stream_client.h"
#include "stream_decoder.h"
#include "streaming_error.h"
#include "topic_parameter.h"
#include "timing_publisher.h"

#include <rclcpp/create_subscription.hpp>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/exceptions.hpp>
#include <rclcpp/node_interfaces/node_waitables.hpp>
#include <rclcpp/waitable.hpp>

#include <algorithm>
#include <atomic>
#include <functional>
#include <limits>

namespace rtsp_image_transport
{

/* From image_transport 6.4 the plugin entry points take node interfaces rather
   than a node. The base interface still lets us attach an executor waitable;
   a TimeSource supplies a ROS clock independently of the node clock interface. */

namespace
{

class ScheduledCB : public rclcpp::Waitable
{
public:
    using Signature = std::function<void()>;
    using SharedPtr = std::shared_ptr<ScheduledCB>;

    ScheduledCB(const Signature& func, const rclcpp::Context::SharedPtr& context);
    void trigger();

    std::size_t get_number_of_ready_guard_conditions() override;
    std::shared_ptr<void> take_data() override;
    std::shared_ptr<void> take_data_by_entity_id(std::size_t id) override;
    void set_on_ready_callback(std::function<void(std::size_t, int)>) override;
    void clear_on_ready_callback() override;
    void add_to_wait_set(rcl_wait_set_t& wait_set) override;
    bool is_ready(const rcl_wait_set_t&) override;
    void execute(const std::shared_ptr<void>&) override;
#if CURRENT_RCLCPP_VERSION >= FKIE_VERSION_TUPLE(29, 4, 0)
    std::vector<std::shared_ptr<rclcpp::TimerBase>> get_timers() const override;
#endif

private:
    Signature func_;
    rclcpp::GuardCondition cond_;
    std::atomic<bool> pending_{false};
};

ScheduledCB::ScheduledCB(const Signature& func, const rclcpp::Context::SharedPtr& context)
    : func_(func), cond_(context)
{
}

void ScheduledCB::trigger()
{
    pending_.store(true);
    cond_.trigger();
}

std::size_t ScheduledCB::get_number_of_ready_guard_conditions()
{
    return 1;
}

std::shared_ptr<void> ScheduledCB::take_data()
{
    return nullptr;
}

std::shared_ptr<void> ScheduledCB::take_data_by_entity_id(std::size_t id)
{
    return nullptr;
}

void ScheduledCB::set_on_ready_callback(std::function<void(std::size_t, int)> callback)
{
    if (!callback)
    {
        clear_on_ready_callback();
        return;
    }
    cond_.set_on_trigger_callback([callback = std::move(callback)](std::size_t count)
                                  { callback(count, 0); });
}

void ScheduledCB::clear_on_ready_callback()
{
    cond_.set_on_trigger_callback(nullptr);
}

void ScheduledCB::add_to_wait_set(rcl_wait_set_t& wait_set)
{
    /* Waitables are collected into the executor's raw rcl wait set. Using
       GuardCondition::add_to_wait_set() instead pins the condition to one
       particular wait-set object, which breaks callers such as spin_some()
       that legitimately construct a fresh executor for every call. */
    const auto result =
        rcl_wait_set_add_guard_condition(&wait_set, &cond_.get_rcl_guard_condition(), nullptr);
    if (result != RCL_RET_OK)
        rclcpp::exceptions::throw_from_rcl_error(result, "failed to add RTSP frame notification to wait set");
}

bool ScheduledCB::is_ready(const rcl_wait_set_t&)
{
    return pending_.load();
}

void ScheduledCB::execute(const std::shared_ptr<void>&)
{
    if (pending_.exchange(false))
        func_();
}

#if CURRENT_RCLCPP_VERSION >= FKIE_VERSION_TUPLE(29, 4, 0)
std::vector<std::shared_ptr<rclcpp::TimerBase>> ScheduledCB::get_timers() const
{
    return {};
}
#endif

}  // namespace

using namespace std::chrono_literals;

/* Where the time stamp on a published image comes from */
enum TimestampSource
{
    /* The sender's clock, taken from RTP/RTCP. Accurate when the camera is
       synchronised, but it is wall clock time and therefore meaningless to a
       node running on simulated time. */
    TimestampFromSender = 0,
    /* The node clock at the moment the frame arrives. Always in the node's own
       time base, at the cost of network jitter. */
    TimestampFromReceiver = 1,
    /* Sender time on a wall clock node, receive time when simulated time is in
       use. */
    TimestampAuto = 2,
};

struct RTSP_IMAGE_TRANSPORT_NO_EXPORT SubscriberPlugin::Config
{
    StreamDecoder::Options decoder;
    std::string frame_id;
    TimestampSource timestamp_source = TimestampAuto;
    int video_subsession = 0;
    bool rtp_over_tcp = false;
    int rtp_buffer_size = static_cast<int>(DEFAULT_RTP_BUFFER_SIZE);
    std::optional<unsigned> rtp_reorder_window_us;
    ReconnectPolicy reconnect_policy = ReconnectAlways;
    std::chrono::milliseconds timeout = 2s;
    std::chrono::milliseconds reconnect_minwait = 100ms;
    std::chrono::milliseconds reconnect_maxwait = 30s;
    /* How far the decoder may fall behind before frames start being dropped.
       This is what bounds steady-state latency once the decoder cannot keep
       up: the queue settles at the rung that matches the shortfall, so the
       number is a latency budget, not a failure threshold. */
    std::chrono::milliseconds max_latency = 200ms;
    /* How long the decoder may be fed without producing a picture before it is
       flushed and restarted at the next key frame. See StreamDecoder::flush().
       Comfortably longer than a key frame interval, so an ordinary GOP is
       never mistaken for a stall. */
    std::chrono::milliseconds decoder_stall_timeout = 2s;
};

using SuperClass = image_transport::SubscriberPlugin;

SubscriberPlugin::SubscriberPlugin()
    : SuperClass(), logger_(rclcpp::get_logger("rtsp_image_transport")), failed_(false),
      config_(std::make_unique<Config>()),
      old_lag_(0s)
{
    global_initialize();
}

SubscriberPlugin::~SubscriberPlugin()
{
    shutdown();
}

void SubscriberPlugin::configureClient()
{
    client_->setVideoSubsession(static_cast<std::size_t>(config_->video_subsession));
    client_->setRtpOverTcp(config_->rtp_over_tcp);
    client_->setRtpBufferSize(static_cast<unsigned>(config_->rtp_buffer_size));
    client_->setRtpReorderWindowUs(config_->rtp_reorder_window_us);
}

void SubscriberPlugin::disconnectClient()
{
    // reset() alone is not a callback barrier: an in-flight Live555 callback
    // may hold the last shared_ptr and keep invoking handlers after it returns.
    if (client_)
        client_->disconnect();
    if (video_publisher_) video_publisher_->reset();
    session_finished_ = false;
    std::lock_guard<std::mutex> lock{queue_mutex_};
    pending_events_.clear();
}

void SubscriberPlugin::shutdown()
{
    std::lock_guard<std::recursive_mutex> state_lock{callback_gate_->mutex};
    if (shutdown_)
        return;
    shutdown_ = true;
    callback_gate_->close();
    ++connection_generation_;
    param_cb_handle_.reset();
    disconnectClient();
    notify_frame_ = {};
    if (auto waitables = node_waitables_.lock(); waitables && scheduled_cb_)
        waitables->remove_waitable(scheduled_cb_, scheduled_cb_group_);
    scheduled_cb_.reset();
    scheduled_cb_group_.reset();
    node_waitables_.reset();
    owned_waitables_.reset();
    {
        std::lock_guard<std::mutex> lock{cooldown_mutex_};
        if (cooldown_timer_)
            cooldown_timer_->cancel();
        cooldown_cb_group_.reset();
        cooldown_timer_.reset();
    }
    client_.reset();
    decoder_.store(nullptr);
    clearQueuedFrames();
    url_subscription_.reset();
    timing_publisher_.reset();
    video_publisher_.reset();
    clock_source_.reset();
}

std::string SubscriberPlugin::getTransportName() const
{
    return "rtsp";
}

std::string SubscriberPlugin::getTopic() const
{
    std::lock_guard<std::recursive_mutex> lock{callback_gate_->mutex};
    return url_subscription_ ? url_subscription_->get_topic_name() : std::string();
}

std::size_t SubscriberPlugin::getNumPublishers() const
{
    std::lock_guard<std::recursive_mutex> lock{callback_gate_->mutex};
    return url_subscription_ ? url_subscription_->get_publisher_count() : 0;
}

/* True when images should be stamped with the time they arrived rather than
   with the sender's clock. Re-evaluated per frame because use_sim_time can be
   switched at runtime. */
bool SubscriberPlugin::useReceiveTimestamps() const
{
    switch (timestamp_source_.load())
    {
        case TimestampFromSender:
            return false;
        case TimestampFromReceiver:
            return true;
        default:
            /* ros_time_is_active() throws on system and steady clocks in
               newer rclcpp releases, so check the type before querying it. */
            return clock_ && clock_->get_clock_type() == RCL_ROS_TIME && clock_->ros_time_is_active();
    }
}

#if !RTSP_IMAGE_TRANSPORT_USES_NODE_INTERFACES
void SubscriberPlugin::subscribeImpl(rclcpp::Node* node, const std::string& base_topic, const Callback& callback,
                                     rmw_qos_profile_t custom_qos, rclcpp::SubscriptionOptions options)
{
    if (shutdown_)
        callback_gate_ = std::make_shared<CallbackGate>();
    std::lock_guard<std::recursive_mutex> state_lock{callback_gate_->mutex};
    shutdown_ = false;
    /* The transport topic carries a latched URL rather than image data, so a
       late joining subscriber has to be able to fetch the current value. That
       fixes reliability, durability and history; every other policy the caller
       asked for is left untouched. */
    custom_qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    custom_qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    custom_qos.depth = 1;
    custom_qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    /* An incompatible publisher otherwise just means no video, with nothing in
       the log to explain it. */
    options.event_callbacks.incompatible_qos_callback = callback_gate_->wrap(
        [this](rclcpp::QOSRequestedIncompatibleQoSInfo& info)
        {
            RCLCPP_ERROR(
                logger_,
                "[%s] the RTSP URL publisher offers an incompatible QoS policy (%d); this transport needs "
                "RELIABLE and TRANSIENT_LOCAL, so no video will arrive",
                topic_name_.c_str(), static_cast<int>(info.last_policy_kind));
        });
    std::function<void(std_msgs::msg::String::ConstSharedPtr)> on_url = callback_gate_->wrap(
        [this, callback](std_msgs::msg::String::ConstSharedPtr msg) { internalCallback(msg, callback); });
    url_subscription_ = node->create_subscription<std_msgs::msg::String>(
        base_topic + "/rtsp", rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(custom_qos), custom_qos),
        std::move(on_url), options);
    logger_ = node->get_logger();
    setupTimingPublisher(node->create_publisher<std_msgs::msg::String>(base_topic + "/timing", 100));
    clock_ = node->get_clock();
    ScheduledCB::SharedPtr scheduled_cb = std::make_shared<ScheduledCB>(
        callback_gate_->wrap([this] { processFrame(); }), node->get_node_base_interface()->get_context());
    scheduled_cb_ = scheduled_cb;
    /* Cached so the hot receive path does not need a dynamic_cast per NAL unit */
    notify_frame_ = [scheduled_cb]() { scheduled_cb->trigger(); };
    scheduled_cb_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    node_waitables_ = node->get_node_waitables_interface();
    node->get_node_waitables_interface()->add_waitable(scheduled_cb_, scheduled_cb_group_);
    topic_name_ = base_topic;
    node_base_ = rclcpp::node_interfaces::get_node_base_interface(node);
    node_timers_ = rclcpp::node_interfaces::get_node_timers_interface(node);
    node_param_ = rclcpp::node_interfaces::get_node_parameters_interface(node);
    failed_ = false;
    param_base_name_ = topicParameterBase(*node, base_topic, getTransportName());
    setupParameters(node_param_.lock());
    video_publisher_ = createVideoMirror(node_param_.lock(), node->get_node_topics_interface(),
                                        param_base_name_, getTopic(), logger_);
    param_cb_handle_ = node_param_.lock()->add_post_set_parameters_callback(callback_gate_->wrap(
        [this](const std::vector<rclcpp::Parameter>& parameters)
        {
            if (parametersConcern(parameters, param_base_name_ + "."))
                updateParameters();
        }));
    updateParameters();
}
#endif

#if RTSP_IMAGE_TRANSPORT_USES_NODE_INTERFACES
void SubscriberPlugin::subscribeImpl(image_transport::RequiredInterfaces node_interfaces,
                                     const std::string& base_topic, const Callback& callback,
                                     rclcpp::QoS custom_qos, rclcpp::SubscriptionOptions options)
{
    if (shutdown_)
        callback_gate_ = std::make_shared<CallbackGate>();
    std::lock_guard<std::recursive_mutex> state_lock{callback_gate_->mutex};
    shutdown_ = false;
    custom_qos.reliable().keep_last(1).transient_local();
    options.event_callbacks.incompatible_qos_callback = callback_gate_->wrap(
        [this](rclcpp::QOSRequestedIncompatibleQoSInfo& info)
        {
            RCLCPP_ERROR(
                logger_,
                "[%s] the RTSP URL publisher offers an incompatible QoS policy (%d); this transport needs "
                "RELIABLE and TRANSIENT_LOCAL, so no video will arrive",
                topic_name_.c_str(), static_cast<int>(info.last_policy_kind));
        });
    std::function<void(std_msgs::msg::String::ConstSharedPtr)> on_url = callback_gate_->wrap(
        [this, callback](std_msgs::msg::String::ConstSharedPtr msg) { internalCallback(msg, callback); });
    auto parameters_interface = node_interfaces.get_node_parameters_interface();
    auto topics_interface = node_interfaces.get_node_topics_interface();
    url_subscription_ = rclcpp::create_subscription<std_msgs::msg::String>(
        parameters_interface, topics_interface, base_topic + "/rtsp", custom_qos, std::move(on_url), options);

    auto node_base = node_interfaces.get_node_base_interface();
    auto node_timers = node_interfaces.get_node_timers_interface();
    auto node_parameters = node_interfaces.get_node_parameters_interface();
    logger_ = node_interfaces.get_node_logging_interface()->get_logger();
    setupTimingPublisher(rclcpp::create_publisher<std_msgs::msg::String>(
        parameters_interface, topics_interface, base_topic + "/timing", rclcpp::QoS(100)));
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    clock_source_ = std::make_unique<rclcpp::TimeSource>();
    clock_source_->attachClock(clock_);
    // TimeSource uses base, topics, logging and parameters to manage /clock.
    // The graph, services and node clock interfaces are retained but unused.
    clock_source_->attachNode(node_base, topics_interface, nullptr, nullptr,
                              node_interfaces.get_node_logging_interface(), nullptr, node_parameters);
    topic_name_ = base_topic;
    node_base_ = node_base;
    node_timers_ = node_timers;
    node_param_ = node_parameters;
    failed_ = false;

    param_base_name_ = topicParameterBase(node_base->get_namespace(), base_topic, getTransportName());

    setupParameters(node_parameters);
    video_publisher_ = createVideoMirror(node_parameters, topics_interface, param_base_name_,
                                        getTopic(), logger_);
    param_cb_handle_ = node_parameters->add_post_set_parameters_callback(callback_gate_->wrap(
        [this](const std::vector<rclcpp::Parameter>& parameters)
        {
            if (parametersConcern(parameters, param_base_name_ + "."))
                updateParameters();
        }));
    updateParameters();

    scheduled_cb_group_ = node_base->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    owned_waitables_ = std::make_shared<rclcpp::node_interfaces::NodeWaitables>(node_base.get());
    node_waitables_ = owned_waitables_;
    auto scheduled_cb = std::make_shared<ScheduledCB>(callback_gate_->wrap([this] { processFrame(); }),
                                                      node_base->get_context());
    scheduled_cb_ = scheduled_cb;
    notify_frame_ = [scheduled_cb] { scheduled_cb->trigger(); };
    owned_waitables_->add_waitable(scheduled_cb_, scheduled_cb_group_);
}
#endif

void SubscriberPlugin::internalCallback(const std_msgs::msg::String::ConstSharedPtr& msg, const Callback& callback)
{
    std::lock_guard<std::recursive_mutex> state_lock{callback_gate_->mutex};
    if (shutdown_)
        return;
    disconnectClient();
    ++connection_generation_;
    decoder_.store(nullptr);
    clearQueuedFrames();
    RCLCPP_DEBUG(logger_, "[%s] received updated RTSP URL: %s", topic_name_.c_str(), msg->data.c_str());
    failed_ = false;
    reconnect_cause_ = ReconnectCause::None;
    old_lag_ = 0s;
    callback_ = callback;
    {
        std::lock_guard<std::mutex> lock{cooldown_mutex_};
        cooldown_ = config_->reconnect_minwait;
        if (cooldown_timer_)
            cooldown_timer_->cancel();
        cooldown_cb_group_.reset();
        cooldown_timer_.reset();
    }
    client_.reset();
    try
    {
        client_ = StreamClient::create(topic_name_, msg->data, logger_);
        configureClient();
        client_->setSessionTimeout(config_->timeout);
        client_->setReceiveStreamDataHandler(std::bind(&SubscriberPlugin::receiveDataStream, this,
                                                       std::placeholders::_1, std::placeholders::_2,
                                                       std::placeholders::_3));
        client_->setSessionTimeoutHandler([this] { scheduleEvent([this] { sessionTimeout(); }); });
        client_->setSubsessionStartedHandler(
            [this](VideoCodec codec, MediaSubsession*)
            { scheduleEvent([this, codec] { subsessionStarted(codec, nullptr); }); });
        client_->setSessionStartedHandler([this] { scheduleEvent([this] { sessionStarted(); }); });
        client_->setSessionFailedHandler(
            [this](int code, const std::string& message)
            { scheduleEvent([this, code, message] { sessionFailed(code, message); }); });
        client_->setSessionFinishedHandler([this] { scheduleEvent([this] { sessionFinished(); }); });
        client_->connect();
    }
    catch (std::exception& e)
    {
        RCLCPP_ERROR(logger_, "[%s] %s", topic_name_.c_str(), e.what());
        failed_ = true;
        clearQueuedFrames();
        reconnect(ReconnectCause::Failure);
    }
}

void SubscriberPlugin::subsessionStarted(VideoCodec codec, MediaSubsession* subsession)
{
    old_lag_ = rclcpp::Duration(0, 0);
    if (video_publisher_ && !compressedVideoFormat(codec))
        RCLCPP_WARN(logger_, "[%s] compressed recording does not support %s", topic_name_.c_str(), videoCodecName(codec).c_str());
    RCLCPP_DEBUG(logger_, "[%s] setting up decoder for %s", topic_name_.c_str(), videoCodecName(codec).c_str());
    auto decoder = std::make_shared<StreamDecoder>(codec, config_->decoder, logger_);
    RCLCPP_INFO(logger_, "[%s] start decoding %s with %s from %s", topic_name_.c_str(),
                videoCodecName(codec).c_str(), decoder->description().c_str(), client_->url().c_str());
    reportMissingHwDecoder(*decoder);
    decoder_.store(std::move(decoder));
    failed_ = false;
}

void SubscriberPlugin::scheduleEvent(std::function<void()> event)
{
    {
        std::lock_guard<std::mutex> lock{queue_mutex_};
        pending_events_.push_back(std::move(event));
    }
    if (notify_frame_)
        notify_frame_();
}

/* Hardware decoding was asked for but we ended up in software. The device probe
   has already run at this point, so listing what the machine can do is free and
   turns a silent performance cliff into an actionable message. */
void SubscriberPlugin::reportMissingHwDecoder(const StreamDecoder& decoder)
{
    if (decoder.isHardwareAccelerated())
        return;
    if (!config_->decoder.use_hw_decoder || config_->decoder.hw_device == "none")
        return;
    std::string available;
    for (const std::string& name : StreamDecoder::availableHwDevices(config_->decoder.hw_device_path))
    {
        if (!available.empty())
            available += ", ";
        available += name;
    }
    RCLCPP_INFO(logger_, "[%s] no hardware decoder available, decoding in software (hardware devices on this "
                         "machine: %s)",
                topic_name_.c_str(), available.empty() ? "none" : available.c_str());
}

void SubscriberPlugin::setupTimingPublisher(rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher)
{
    timing_publisher_ = std::make_unique<TimingPublisher>(
        [publisher = std::move(publisher), source = std::string(url_subscription_->get_topic_name()),
         instance = std::chrono::steady_clock::now().time_since_epoch().count()](const TimingObservation& record)
        {
            if (publisher->get_subscription_count() == 0)
                return;
            std_msgs::msg::String message;
            message.data = record.json(source, instance);
            publisher->publish(message);
        }, logger_);
}

void SubscriberPlugin::receiveDataStream(VideoCodec codec, MediaSubsession* subsession, const FrameDataPtr& data)
{
    const auto received_at = std::chrono::steady_clock::now();
    RCLCPP_DEBUG_THROTTLE(logger_, *steady_clock_, 30000, "[%s] receiving video frames from RTSP stream",
                          topic_name_.c_str());
    if (useReceiveTimestamps())
    {
        /* The RTP presentation time is the sender's wall clock, which says
           nothing about the node's time base when that is simulated. */
        data->setStamp(clock_->now());
    }
    if (video_publisher_)
    {
        try
        {
            video_publisher_->enqueue(codec, data, data->stamp(), *video_frame_id_.load());
        }
        catch (const std::exception& e)
        {
            video_publisher_->reset();
            RCLCPP_WARN_THROTTLE(logger_, *steady_clock_, 5000, "Compressed video enqueue failed: %s", e.what());
        }
    }
    pushFrame(data, received_at);
    if (notify_frame_)
        notify_frame_();
    if (timing_publisher_)
        timing_publisher_->enqueue({timing_ingress_id_++, data->receiveUtcNs(), data->receiveMonotonicNs(),
                                    data->presentationStamp().nanoseconds(), codec,
                                    subsession ? std::optional{subsession->rtpTimestampFrequency()} : std::nullopt,
                                    data->rtp_timestamp, data->rtp_ssrc, data->rtcp_synchronized});
}

void SubscriberPlugin::setupParameters(
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr& node_parameters)
{
    using rcl_interfaces::msg::ParameterDescriptor;
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".frame_id", rclcpp::ParameterValue(config_->frame_id),
        ParameterDescriptor().set__description(
            "frame_id assigned to decoded images (RTSP video carries no ROS header)"));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".use_hw_decoder",
        rclcpp::ParameterValue(config_->decoder.use_hw_decoder),
        ParameterDescriptor().set__description("use GPU accelerated video decoding if possible"));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".hw_device", rclcpp::ParameterValue(config_->decoder.hw_device),
        ParameterDescriptor().set__description(
            "hardware device for video decoding: auto, none, or a specific FFmpeg device "
            "(cuda, vaapi, qsv, vdpau, drm, vulkan, videotoolbox, d3d11va)"));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".hw_device_path",
        rclcpp::ParameterValue(config_->decoder.hw_device_path),
        ParameterDescriptor().set__description(
            "which GPU to decode on when the machine has several: a DRM render node such as "
            "/dev/dri/renderD128 for VAAPI and Quick Sync, or a device index for CUDA "
            "(empty = let FFmpeg choose)"));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".decoder", rclcpp::ParameterValue(config_->decoder.decoder),
        ParameterDescriptor().set__description(
            "force a specific FFmpeg decoder, e.g. hevc_cuvid or h264_qsv (empty = choose automatically)"));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".low_latency", rclcpp::ParameterValue(config_->decoder.low_latency),
        ParameterDescriptor().set__description("decode with minimal buffering; disable for streams with B-frames"));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".timestamp_source",
        rclcpp::ParameterValue(static_cast<int>(config_->timestamp_source)),
        ParameterDescriptor()
            .set__description("image time stamp source (0 = sender clock via RTCP, 1 = time of reception, "
                              "2 = automatic: sender clock unless simulated time is in use)")
            .set__integer_range({rcl_interfaces::msg::IntegerRange().set__from_value(0).set__to_value(2)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".video_subsession",
        rclcpp::ParameterValue(config_->video_subsession),
        ParameterDescriptor()
            .set__description("zero-based supported video subsession to decode")
            .set__integer_range({rcl_interfaces::msg::IntegerRange().set__from_value(0).set__to_value(31)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".rtp_over_tcp", rclcpp::ParameterValue(config_->rtp_over_tcp),
        ParameterDescriptor().set__description(
            "carry RTP interleaved over the RTSP TCP connection instead of its own UDP sockets. Off by "
            "default: TCP retransmits and reorders, and a live viewer waits behind data it will never "
            "use, so a lost packet costs latency rather than a frame. Turn it on for a lossy link where "
            "artefacts matter more than delay, or for a server that will not do UDP"));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".rtp_buffer_size",
        rclcpp::ParameterValue(config_->rtp_buffer_size),
        ParameterDescriptor()
            .set__description("receive buffer requested for the RTP socket [bytes], UDP only "
                              "(0 = keep the system default)")
            .set__integer_range({rcl_interfaces::msg::IntegerRange().set__from_value(0).set__to_value(64 << 20)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".rtp_reorder_window_us", rclcpp::ParameterValue(-1),
        ParameterDescriptor()
            .set__description("UDP packet reordering window in microseconds (-1 keeps Live555's default, "
                              "0 skips missing packets immediately)")
            .set__integer_range({rcl_interfaces::msg::IntegerRange().set__from_value(-1)
                                 .set__to_value(std::numeric_limits<unsigned>::max())}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".drop_corrupt_frames",
        rclcpp::ParameterValue(config_->decoder.drop_corrupt_frames),
        ParameterDescriptor().set__description(
            "drop frames the decoder could not fully reconstruct instead of publishing the concealed "
            "result; trades artefacts for stutter on a lossy stream"));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".sws_threads",
        rclcpp::ParameterValue(config_->decoder.sws_threads),
        ParameterDescriptor()
            .set__description("worker threads for the YUV to BGR conversion (0 = one per hardware thread); "
                              "changes apply to the next converted image without restarting the decoder; "
                              "the default limits CPU contention between concurrent streams")
            .set__integer_range({rcl_interfaces::msg::IntegerRange().set__from_value(0).set__to_value(64)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".max_latency",
        rclcpp::ParameterValue(1e-3 * config_->max_latency.count()),
        ParameterDescriptor()
            .set__description("how far the decoder may fall behind in steady receive time before frames are "
                              "dropped [s]; this is the "
                              "latency budget the queue settles at when the decoder cannot keep up. Non-intra "
                              "frames go first, non-key frames at twice this, everything at four times "
                              "(0 = never drop, and let latency grow instead). When enabled, the pending "
                              "queue is also limited to 120 access units or 64 MiB")
            .set__floating_point_range(
                {rcl_interfaces::msg::FloatingPointRange().set__from_value(0).set__to_value(10)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".decoder_stall_timeout",
        rclcpp::ParameterValue(1e-3 * config_->decoder_stall_timeout.count()),
        ParameterDescriptor()
            .set__description("flush the decoder when it has been fed for "
                              "this long [s] without producing an image; packet loss can leave a decoder "
                              "rejecting every slice while RTP keeps arriving, which the session timeout cannot "
                              "detect. A second stall retries the session if the failure policy permits (0 = disable watchdog)")
            .set__floating_point_range(
                {rcl_interfaces::msg::FloatingPointRange().set__from_value(0).set__to_value(60)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".reconnect_policy",
        rclcpp::ParameterValue(static_cast<int>(config_->reconnect_policy)),
        ParameterDescriptor()
            .set__description("client reconnect policy (0 = never, 1 = on timeout, 2 = on failure, 3 = always)")
            .set__integer_range({rcl_interfaces::msg::IntegerRange().set__from_value(0).set__to_value(3)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".timeout", rclcpp::ParameterValue(1e-3 * config_->timeout.count()),
        ParameterDescriptor()
            .set__description("client session timeout [s] (0 = unlimited)")
            .set__floating_point_range(
                {rcl_interfaces::msg::FloatingPointRange().set__from_value(0).set__to_value(60)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".reconnect_minwait",
        rclcpp::ParameterValue(1e-3 * config_->reconnect_minwait.count()),
        ParameterDescriptor()
            .set__description("minimum delay between connection attempts [s]")
            .set__floating_point_range(
                {rcl_interfaces::msg::FloatingPointRange().set__from_value(0).set__to_value(60)}));
    declareParameterIfMissing(
        node_parameters, param_base_name_ + ".reconnect_maxwait",
        rclcpp::ParameterValue(1e-3 * config_->reconnect_maxwait.count()),
        ParameterDescriptor()
            .set__description("maximum delay between connection attempts [s]")
            .set__floating_point_range(
                {rcl_interfaces::msg::FloatingPointRange().set__from_value(0).set__to_value(600)}));
}

void SubscriberPlugin::updateParameters()
{
    std::lock_guard<std::recursive_mutex> state_lock{callback_gate_->mutex};
    if (shutdown_)
        return;
    static constexpr int LVL_CODEC = 1;
    static constexpr int LVL_CONNECTION = 2;

    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr np = node_param_.lock();
    if (!np)
        return;
    Config new_config;
    new_config.frame_id = np->get_parameter(param_base_name_ + ".frame_id").as_string();
    new_config.decoder.use_hw_decoder = np->get_parameter(param_base_name_ + ".use_hw_decoder").as_bool();
    new_config.decoder.hw_device = np->get_parameter(param_base_name_ + ".hw_device").as_string();
    new_config.decoder.hw_device_path = np->get_parameter(param_base_name_ + ".hw_device_path").as_string();
    new_config.decoder.decoder = np->get_parameter(param_base_name_ + ".decoder").as_string();
    new_config.decoder.low_latency = np->get_parameter(param_base_name_ + ".low_latency").as_bool();
    new_config.timestamp_source =
        static_cast<TimestampSource>(np->get_parameter(param_base_name_ + ".timestamp_source").as_int());
    new_config.video_subsession =
        static_cast<int>(np->get_parameter(param_base_name_ + ".video_subsession").as_int());
    new_config.rtp_over_tcp = np->get_parameter(param_base_name_ + ".rtp_over_tcp").as_bool();
    new_config.rtp_buffer_size =
        static_cast<int>(np->get_parameter(param_base_name_ + ".rtp_buffer_size").as_int());
    const auto window = np->get_parameter(param_base_name_ + ".rtp_reorder_window_us").as_int();
    if (window >= 0)
        new_config.rtp_reorder_window_us = static_cast<unsigned>(window);
    new_config.decoder.drop_corrupt_frames =
        np->get_parameter(param_base_name_ + ".drop_corrupt_frames").as_bool();
    new_config.decoder.sws_threads =
        static_cast<int>(np->get_parameter(param_base_name_ + ".sws_threads").as_int());
    new_config.max_latency = std::chrono::milliseconds(static_cast<std::chrono::milliseconds::rep>(
        1000 * np->get_parameter(param_base_name_ + ".max_latency").as_double()));
    new_config.decoder_stall_timeout = std::chrono::milliseconds(static_cast<std::chrono::milliseconds::rep>(
        1000 * np->get_parameter(param_base_name_ + ".decoder_stall_timeout").as_double()));
    new_config.reconnect_policy =
        static_cast<ReconnectPolicy>(np->get_parameter(param_base_name_ + ".reconnect_policy").as_int());
    new_config.timeout = std::chrono::milliseconds(static_cast<std::chrono::milliseconds::rep>(
        1000 * np->get_parameter(param_base_name_ + ".timeout").as_double()));
    new_config.reconnect_minwait = std::chrono::milliseconds(static_cast<std::chrono::milliseconds::rep>(
        1000 * np->get_parameter(param_base_name_ + ".reconnect_minwait").as_double()));
    new_config.reconnect_maxwait = std::chrono::milliseconds(static_cast<std::chrono::milliseconds::rep>(
        1000 * np->get_parameter(param_base_name_ + ".reconnect_maxwait").as_double()));
    // Compare effective settings, including the anti-spin floor. Comparing a
    // raw zero maximum with the stored floor reset backoff on unrelated edits.
    new_config.reconnect_maxwait =
        std::max({new_config.reconnect_maxwait, new_config.reconnect_minwait, 100ms});

    int changelevel = 0;
    if (new_config.decoder.use_hw_decoder != config_->decoder.use_hw_decoder
        || new_config.decoder.low_latency != config_->decoder.low_latency
        || new_config.decoder.hw_device != config_->decoder.hw_device
        || new_config.decoder.hw_device_path != config_->decoder.hw_device_path
        || new_config.decoder.decoder != config_->decoder.decoder
        || new_config.decoder.drop_corrupt_frames != config_->decoder.drop_corrupt_frames)
        changelevel |= LVL_CODEC;
    /* The transport is chosen in the SETUP request and the RTP socket is sized
       right before it, so either change needs a new session. */
    if (new_config.video_subsession != config_->video_subsession
        || new_config.rtp_over_tcp != config_->rtp_over_tcp
        || new_config.rtp_buffer_size != config_->rtp_buffer_size
        || (!new_config.rtp_over_tcp && new_config.rtp_reorder_window_us != config_->rtp_reorder_window_us))
        changelevel |= LVL_CONNECTION;

    const bool retry_settings_changed = new_config.reconnect_policy != config_->reconnect_policy ||
                                        new_config.reconnect_minwait != config_->reconnect_minwait ||
                                        new_config.reconnect_maxwait != config_->reconnect_maxwait;
    *config_ = new_config;
    timestamp_source_.store(config_->timestamp_source);
    if (video_publisher_) video_frame_id_.store(std::make_shared<const std::string>(config_->frame_id));
    {
        std::lock_guard<std::mutex> lock{queue_mutex_};
        bound_queue_ = config_->max_latency > 0ms;
        trimQueuedFrames();
    }
    try
    {
        if (retry_settings_changed)
        {
            std::lock_guard<std::mutex> lock{cooldown_mutex_};
            cooldown_ = config_->reconnect_minwait;
        }
        if (client_)
        {
            client_->setSessionTimeout(config_->timeout);
            if (changelevel & (LVL_CONNECTION | LVL_CODEC))
            {
                reconnect(ReconnectCause::Reconfigure);
                return;
            }
            if (retry_settings_changed && failed_ && reconnect_cause_ != ReconnectCause::None)
            {
                reconnect(reconnect_cause_);
                return;
            }
        }
        if (auto decoder = decoder_.load())
            decoder->setSwsThreads(config_->decoder.sws_threads);
    }
    catch (std::exception& e)
    {
        RCLCPP_ERROR(logger_, "[%s] %s", topic_name_.c_str(), e.what());
        failed_ = true;
        clearQueuedFrames();
        reconnect(ReconnectCause::Failure);
    }
}

void SubscriberPlugin::processFrame()
{
    const auto gate = callback_gate_;
    std::lock_guard<std::recursive_mutex> state_lock{gate->mutex};
    if (shutdown_)
        return;
    using namespace std::chrono_literals;
    try
    {
        for (;;)
        {
            std::function<void()> event;
            {
                std::lock_guard<std::mutex> lock{queue_mutex_};
                if (pending_events_.empty())
                    break;
                event = std::move(pending_events_.front());
                pending_events_.pop_front();
            }
            event();
        }
        std::shared_ptr<StreamDecoder> decoder = decoder_.load();
        if (failed_ || !decoder)
            return;
        /* The rungs of the drop ladder, derived from the latency budget. The
           queue settles on whichever one matches how far the decoder is
           behind, so these thresholds are what steady-state latency converges
           to under sustained overload — not a rarely-reached safety net.
           max_latency of zero switches dropping off entirely. */
        const bool may_drop = config_->max_latency > 0ms;
        const rclcpp::Duration drop_non_intra{config_->max_latency};
        const rclcpp::Duration drop_non_key{2 * config_->max_latency};
        const rclcpp::Duration drop_all{4 * config_->max_latency};
        // Yield to other streams and executor callbacks even if reception is
        // faster than decoding. At least one access unit is handled each time.
        const auto deadline = std::chrono::steady_clock::now() + 8ms;
        for (std::size_t processed = 0; processed < 16; ++processed)
        {
            if (processed > 0 && std::chrono::steady_clock::now() >= deadline)
                break;
            QueuedFrame frame = popFrame();
            if (!frame.data)
                break;
            const rclcpp::Duration lag{std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - frame.received_at)};
            const bool dropping = may_drop && lag >= drop_non_intra;
            if (may_drop && lag >= drop_all)
            {
                if (old_lag_ < drop_all)
                {
                    RCLCPP_WARN(logger_, "[%s] decoder is %.0f ms behind; discarding all frames",
                                topic_name_.c_str(), 1e-6 * lag.nanoseconds());
                    old_lag_ = lag;
                }
                decoder->setDecodeFrames(StreamDecoder::DecodeFrames::None);
            }
            else if (may_drop && lag >= drop_non_key)
            {
                if (old_lag_ < drop_non_key)
                {
                    RCLCPP_WARN(logger_, "[%s] decoder is %.0f ms behind; discarding non-key frames",
                                topic_name_.c_str(), 1e-6 * lag.nanoseconds());
                    old_lag_ = lag;
                }
                decoder->setDecodeFrames(StreamDecoder::DecodeFrames::Key);
            }
            else if (may_drop && lag >= drop_non_intra)
            {
                if (old_lag_ < drop_non_intra)
                {
                    RCLCPP_WARN(logger_, "[%s] decoder is %.0f ms behind; discarding non-intra frames",
                                topic_name_.c_str(), 1e-6 * lag.nanoseconds());
                    old_lag_ = lag;
                }
                decoder->setDecodeFrames(StreamDecoder::DecodeFrames::Intra);
            }
            else
            {
                decoder->setDecodeFrames(StreamDecoder::DecodeFrames::All);
                old_lag_ = 0s;
            }
            const auto withheld_before = decoder->framesBeforeKeyframe();
            bool decode_error = false;
            try
            {
                decoder->decodeVideo(frame.data);
            }
            catch (const DecodingError& e)
            {
                decode_error = true;
                RCLCPP_WARN_THROTTLE(logger_, *steady_clock_, 5000, "[%s] %s", topic_name_.c_str(), e.what());
            }
            bool produced = false;
            while (sensor_msgs::msg::Image::UniquePtr decoded = decoder->nextFrame())
            {
                // PLAY can succeed on a camera that never sends a picture.
                // Reset backoff only after decoding proves the feed works.
                if (reconnect_cause_ != ReconnectCause::None)
                {
                    std::lock_guard<std::mutex> lock{cooldown_mutex_};
                    cooldown_ = config_->reconnect_minwait;
                    reconnect_cause_ = ReconnectCause::None;
                }
                decoded->header.frame_id = config_->frame_id;
                sensor_msgs::msg::Image::ConstSharedPtr img(std::move(decoded));
                produced = true;
                // The user may shut down this subscription in its callback.
                const auto callback = callback_;
                const auto generation = connection_generation_;
                callback(img);
                if (!gate->active || generation != connection_generation_)
                    return;
            }
            // Preserve the initial late-join grace period. After a flush,
            // decoded pictures withheld by the key-frame gate are progress,
            // while a decoder that accepts input silently still needs recovery.
            const bool acquiring = decoder->awaitingKeyframe() && !decode_error &&
                (!flushed_for_stall_ || decoder->framesBeforeKeyframe() > withheld_before);
            if (decoderNeedsReconnect(*decoder, produced, dropping || acquiring))
            {
                reconnect(ReconnectCause::Failure);
                return;
            }
        }
    }
    catch (const std::exception& e)
    {
        if (!gate->active)
            return;
        RCLCPP_ERROR(logger_, "[%s] %s", topic_name_.c_str(), e.what());
        failed_ = true;
        clearQueuedFrames();
        reconnect(ReconnectCause::Failure);
    }
    bool pending;
    {
        std::lock_guard<std::mutex> lock{queue_mutex_};
        pending = !queue_.empty() || !pending_events_.empty();
    }
    if (pending && notify_frame_)
        notify_frame_();
    if (!pending && session_finished_)
    {
        session_finished_ = false;
        reconnect(ReconnectCause::Finished);
    }
}

bool SubscriberPlugin::decoderNeedsReconnect(StreamDecoder& decoder, bool produced, bool intentional_wait)
{
    const auto now = std::chrono::steady_clock::now();
    if (produced)
        flushed_for_stall_ = false;
    if (produced || intentional_wait || config_->decoder_stall_timeout == 0ms || last_image_out_.time_since_epoch() == 0s)
    {
        last_image_out_ = now;
        return false;
    }
    if (now - last_image_out_ < config_->decoder_stall_timeout)
        return false;

    last_image_out_ = now;
    if (flushed_for_stall_)
    {
        if (!reconnectAfterFailure(config_->reconnect_policy))
            return false;
        RCLCPP_WARN(logger_, "[%s] decoder still stalled after flushing; reconnecting for fresh stream configuration",
                    topic_name_.c_str());
        return true;
    }

    decoder.flush();
    flushed_for_stall_ = true;
    ++decoder_stalls_;
    RCLCPP_WARN(logger_, "[%s] no decoded image for %.1f s; flushing decoder (%zu stalls so far)",
                topic_name_.c_str(), 1e-3 * config_->decoder_stall_timeout.count(), decoder_stalls_);
    return false;
}

void SubscriberPlugin::sessionStarted()
{
    std::lock_guard<std::mutex> lock{cooldown_mutex_};
    if (cooldown_timer_)
        cooldown_timer_->cancel();
    cooldown_timer_.reset();
}

void SubscriberPlugin::sessionTimeout()
{
    RCLCPP_ERROR(logger_, "[%s] session timeout for stream at %s", topic_name_.c_str(),
                 client_ ? client_->url().c_str() : "(unknown)");
    reconnect(ReconnectCause::Timeout);
}

void SubscriberPlugin::sessionFailed(int code, const std::string& message)
{
    RCLCPP_ERROR(logger_, "[%s] %s failed. %s (%d)", topic_name_.c_str(),
                 client_ ? client_->url().c_str() : "(unknown)", message.c_str(), code);
    reconnect(code == 408 ? ReconnectCause::Timeout : ReconnectCause::Failure);
}

void SubscriberPlugin::sessionFinished()
{
    RCLCPP_INFO(logger_, "[%s] end of video stream", topic_name_.c_str());
    // The extractor may have queued its final picture immediately before EOF.
    // Drain it on the executor before reconnect() discards the session queue.
    session_finished_ = true;
}

bool SubscriberPlugin::reconnectAllowed() const
{
    switch (reconnect_cause_)
    {
    case ReconnectCause::Timeout:
        return reconnectAfterTimeout(config_->reconnect_policy);
    case ReconnectCause::Failure:
        return reconnectAfterFailure(config_->reconnect_policy);
    case ReconnectCause::Finished:
        return reconnectAfterNormalEnd(config_->reconnect_policy);
    case ReconnectCause::Reconfigure:
        return true;
    default:
        return false;
    }
}

void SubscriberPlugin::reconnect(ReconnectCause cause)
{
    if (shutdown_ || !client_)
        return;
    disconnectClient();
    ++connection_generation_;
    failed_ = true;
    reconnect_cause_ = cause;
    decoder_.store(nullptr);
    configureClient();
    clearQueuedFrames();
    {
        std::lock_guard<std::mutex> lock{cooldown_mutex_};
        if (cooldown_timer_)
            cooldown_timer_->cancel();
        cooldown_timer_.reset();
    }
    if (!reconnectAllowed())
        return;
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr nb = node_base_.lock();
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr nt = node_timers_.lock();
    if (nb && nt)
    {
        // Session events and timer callbacks are serialized by callback_gate_.
        std::lock_guard<std::mutex> lock{cooldown_mutex_};
        // Even a requested zero wait yields for at least one millisecond.
        cooldown_ = std::clamp(cooldown_, 1ms, config_->reconnect_maxwait);
        RCLCPP_INFO(logger_, "[%s] new connection attempt in %0.3lf seconds", topic_name_.c_str(),
                    1e-3 * cooldown_.count());
        /* One group for every retry timer: the node keeps a list entry per
           group ever created, and each new one makes the executor rebuild its
           entity collection. */
        if (!cooldown_cb_group_)
            cooldown_cb_group_ = nb->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        cooldown_timer_ = std::make_shared<rclcpp::WallTimer<rclcpp::VoidCallbackType>>(
            cooldown_,
            callback_gate_->wrap([this, generation = connection_generation_]
                                 { cooldownTimerCallback(generation); }),
            nb->get_context());
        nt->add_timer(cooldown_timer_, cooldown_cb_group_);
        cooldown_ = nextReconnectCooldown(cooldown_, config_->reconnect_maxwait);
    }
}

void SubscriberPlugin::cooldownTimerCallback(std::uint64_t generation)
{
    std::lock_guard<std::recursive_mutex> state_lock{callback_gate_->mutex};
    if (shutdown_ || generation != connection_generation_ || !reconnectAllowed())
        return;
    // A timer event already taken by an executor may survive cancellation.
    // Claim this retry once so another event from the same timer is stale.
    ++connection_generation_;
    {
        std::lock_guard<std::mutex> lock{cooldown_mutex_};
        // Releasing our shared_ptr does not cancel a timer the executor has
        // already taken. Explicitly disarm this one-shot retry before connect.
        if (cooldown_timer_)
            cooldown_timer_->cancel();
        cooldown_timer_.reset();
    }
    clearQueuedFrames();
    if (!client_)
        return;
    try
    {
        client_->connect();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(logger_, "[%s] %s", topic_name_.c_str(), e.what());
        reconnect(ReconnectCause::Failure);
    }
}

void SubscriberPlugin::pushFrame(const FrameDataPtr& frame, std::chrono::steady_clock::time_point received_at)
{
    std::lock_guard<std::mutex> lock{queue_mutex_};
    queue_.push_back({frame, received_at});
    queued_bytes_ += frame->length();
    trimQueuedFrames();
}

void SubscriberPlugin::trimQueuedFrames()
{
    while (bound_queue_ && (queue_.size() > MAX_QUEUED_FRAMES || queued_bytes_ > MAX_QUEUED_BYTES))
    {
        // Keep the initial parameter sets until the decoder has seen them.
        // Discard the oldest remaining work so newer pictures can catch up.
        auto oldest = queue_.begin();
        if (preserve_first_frame_ && queue_.size() > 1)
            ++oldest;
        queued_bytes_ -= oldest->data->length();
        queue_.erase(oldest);
    }
}

SubscriberPlugin::QueuedFrame SubscriberPlugin::popFrame()
{
    std::lock_guard<std::mutex> lock{queue_mutex_};
    if (queue_.empty())
        return {};
    QueuedFrame frame = std::move(queue_.front());
    queued_bytes_ -= frame.data->length();
    queue_.pop_front();
    preserve_first_frame_ = false;
    return frame;
}

void SubscriberPlugin::clearQueuedFrames()
{
    {
        std::lock_guard<std::mutex> lock{queue_mutex_};
        queue_.clear();
        queued_bytes_ = 0;
        preserve_first_frame_ = true;
    }
    /* A new session starts its own stall window; the old one's silence says
       nothing about the decoder that is about to be fed. */
    last_image_out_ = {};
    flushed_for_stall_ = false;
}

}  // namespace rtsp_image_transport

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rtsp_image_transport::SubscriberPlugin, image_transport::SubscriberPlugin)
