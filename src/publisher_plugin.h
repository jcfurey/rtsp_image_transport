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
#ifndef RTSP_IMAGE_TRANSPORT_PUBLISHER_PLUGIN_H_
#define RTSP_IMAGE_TRANSPORT_PUBLISHER_PLUGIN_H_

#include "init.h"
#include "callback_gate.h"
#include "graph_monitor.h"
#include "rtsp_image_transport_export.h"
#include "stream_clock.h"

#include <image_transport/simple_publisher_plugin.hpp>
#include <rclcpp/graph_listener.hpp>
#include <rclcpp/node_interfaces/node_base_interface.hpp>
#include <rclcpp/node_interfaces/node_interfaces.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/node_interfaces/node_timers_interface.hpp>
#include <rclcpp/timer.hpp>
#include <std_msgs/msg/string.hpp>

namespace rtsp_image_transport
{

class StreamEncoder;
class StreamServer;
class GraphMonitor;
class CompressedVideoPublisher;

class RTSP_IMAGE_TRANSPORT_EXPORT PublisherPlugin
    : public image_transport::SimplePublisherPlugin<std_msgs::msg::String>,
      private GraphMonitorListener
{
public:
    PublisherPlugin();
    ~PublisherPlugin() override;
    void shutdown() override;

    std::string getTransportName() const override;
    std::size_t getNumSubscribers() const override;

protected:
#if !RTSP_IMAGE_TRANSPORT_USES_NODE_INTERFACES
    void advertiseImpl(rclcpp::Node* node, const std::string& base_topic, rmw_qos_profile_t custom_qos,
                       rclcpp::PublisherOptions options) override;
#endif
#if RTSP_IMAGE_TRANSPORT_USES_NODE_INTERFACES
    /* Newer image_transport releases pass only their required node interfaces.
       They do not include the graph interface, so this path relies on the RTSP
       server's active-stream state instead of the graph-listener optimization. */
    void advertiseImpl(image_transport::RequiredInterfaces node_interfaces, const std::string& base_topic,
                       rclcpp::QoS custom_qos, rclcpp::PublisherOptions options) override;
#endif
    void publish(const sensor_msgs::msg::Image& image, const PublisherT& publisher) const override;

private:
    using DemandInterfaces = rclcpp::node_interfaces::NodeInterfaces<
        rclcpp::node_interfaces::NodeBaseInterface, rclcpp::node_interfaces::NodeParametersInterface,
        rclcpp::node_interfaces::NodeTimersInterface>;

    void setupParameters(const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr& node_parameters);
    static rcl_interfaces::msg::SetParametersResult validateParameters(
        const std::vector<rclcpp::Parameter>& parameters, const std::string& codec_parameter, bool video_enabled = false);
    void setupMatchedCallback(rclcpp::PublisherOptions& options);
    void setupDemandMonitor(DemandInterfaces node_interfaces);
    void onPublisherMatched(rclcpp::MatchedInfo& info);
    void updateDemand();
    void forwardDemand(rclcpp::MatchedInfo info);
    void updateParameters();
    void onGraphChange() override;

    struct Config;
    std::shared_ptr<CallbackGate> callback_gate_ = std::make_shared<CallbackGate>();
    rclcpp::Logger logger_;
    rclcpp::node_interfaces::NodeParametersInterface::WeakPtr node_param_;
    std::string topic_name_, param_base_name_;
    std::unique_ptr<Config> config_;
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr param_validate_handle_;
    rclcpp::Node::PostSetParametersCallbackHandle::SharedPtr param_cb_handle_;
    std::shared_ptr<StreamServer> server_;
    std::shared_ptr<GraphMonitor> graph_monitor_;
    rclcpp::CallbackGroup::SharedPtr demand_cb_group_;
    rclcpp::TimerBase::SharedPtr demand_timer_;
    rclcpp::PublisherMatchedCallbackType source_demand_callback_;
    std::mutex demand_state_mutex_, demand_callback_mutex_;
    std::size_t ros_subscriber_count_ = 0;
    bool video_demand_active_ = false;
    mutable std::unique_ptr<StreamEncoder> encoder_;
    std::unique_ptr<CompressedVideoPublisher> video_publisher_;
    bool encodingDemand() const; // caller holds mutex_
    /* Maps ROS image stamps onto the wall clock timeline RTP and RTCP expect.
       Deliberately a system clock rather than the node clock, which may be
       simulated. */
    rclcpp::Clock::SharedPtr system_clock_, steady_clock_;
    mutable StreamClock stream_clock_;
    mutable std::mutex mutex_;
    mutable bool update_url_, failed_;
    bool shutdown_ = false;
    mutable std::chrono::steady_clock::time_point encoder_retry_after_{};
    mutable bool hardware_failed_ = false;
};

}  // namespace rtsp_image_transport

#endif
