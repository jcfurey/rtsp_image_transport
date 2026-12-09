/****************************************************************************
 *
 * rtsp_image_transport
 * Copyright © 2021-2025 Fraunhofer FKIE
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
#ifndef RTSP_IMAGE_TRANSPORT_TOPIC_PARAMETER_H_
#define RTSP_IMAGE_TRANSPORT_TOPIC_PARAMETER_H_

#include <rclcpp/node.hpp>

#include <algorithm>
#include <string>
#include <vector>

namespace rtsp_image_transport
{

// Repeated plugin setup and parameter overrides may leave parameters declared.
inline void declareParameterIfMissing(
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr& parameters, const std::string& name,
    const rclcpp::ParameterValue& value, const rcl_interfaces::msg::ParameterDescriptor& descriptor)
{
    if (!parameters->has_parameter(name))
        parameters->declare_parameter(name, value, descriptor);
}

inline std::string topicParameterBase(const std::string& node_namespace, const std::string& base_topic,
                                      const std::string& transport)
{
    std::string parameter = base_topic;

    /* image_transport may pass either a resolved absolute topic or the original
       relative topic. Only remove the node namespace when it is actually a
       prefix; blindly removing namespace.length() corrupts relative names. */
    if (node_namespace != "/" && parameter.starts_with(node_namespace)
        && (parameter.size() == node_namespace.size() || parameter[node_namespace.size()] == '/'))
    {
        parameter.erase(0, node_namespace.size());
    }
    while (!parameter.empty() && parameter.front() == '/')
        parameter.erase(parameter.begin());

    std::replace(parameter.begin(), parameter.end(), '/', '.');
    if (!parameter.empty())
        parameter.push_back('.');
    parameter += transport;
    return parameter;
}

inline std::string topicParameterBase(const rclcpp::Node& node, const std::string& base_topic,
                                      const std::string& transport)
{
    return topicParameterBase(node.get_effective_namespace(), base_topic, transport);
}

/* Whether a parameter change touches anything under `prefix`. The node-wide
   post-set callback fires for every parameter of the node, and a transport
   reacting to unrelated ones reset its retry backoff and rebuilt failed
   sessions or servers. */
inline bool parametersConcern(const std::vector<rclcpp::Parameter>& parameters, const std::string& prefix)
{
    return std::any_of(parameters.begin(), parameters.end(),
                       [&prefix](const rclcpp::Parameter& p) { return p.get_name().starts_with(prefix); });
}

/* The absolute topic name a relative one resolves to when nothing remaps it. */
inline std::string unremappedTopicName(const std::string& node_namespace, const std::string& default_name)
{
    std::string name = node_namespace == "/" ? std::string() : node_namespace;
    while (!name.empty() && name.back() == '/')
        name.pop_back();
    name += '/';
    name += default_name;
    return name;
}

/* Whether the caller actually remapped a relative topic name.
   resolve_topic_name() always hands back an absolute name — "image" becomes
   "/image", or "/robot/image" under a namespace — so comparing its result
   against the relative default can never match, and a check written that way
   silently never fires. */
inline bool topicWasRemapped(const std::string& resolved_topic, const std::string& node_namespace,
                             const std::string& default_name)
{
    return resolved_topic != unremappedTopicName(node_namespace, default_name);
}

}  // namespace rtsp_image_transport

#endif
