// SPDX-License-Identifier: Apache-2.0
#ifndef RTSP_IMAGE_TRANSPORT_PLACEHOLDER_IMAGE_H_
#define RTSP_IMAGE_TRANSPORT_PLACEHOLDER_IMAGE_H_

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace rtsp_image_transport
{

// Advertise the raw image topic alongside an external stream's URL without
// downloading or decoding the actual video.
inline sensor_msgs::msg::Image makePlaceholderImage()
{
    sensor_msgs::msg::Image image;
    image.height = 1;
    image.width = 1;
    image.encoding = sensor_msgs::image_encodings::BGR8;
    image.step = 3;
    image.data = {0, 0, 0};
    return image;
}

}  // namespace rtsp_image_transport

#endif
