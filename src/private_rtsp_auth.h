// SPDX-License-Identifier: Apache-2.0
#ifndef RTSP_IMAGE_TRANSPORT_PRIVATE_RTSP_AUTH_H_
#define RTSP_IMAGE_TRANSPORT_PRIVATE_RTSP_AUTH_H_

#include <optional>
#include <string>
#include <string_view>

namespace rtsp_image_transport
{

struct PrivateRtspCredentials
{
    std::string username;
    std::string password;
};

// Exact endpoint or one decimal digit appended to an explicitly allowed base.
// The legacy Neousys configuration restricts the digit to its six camera ports.
bool matchesPrivateRtspUrl(std::string_view url, std::string_view exact_url,
                           std::string_view numbered_base, char last_digit = '9') noexcept;

// Only read an owner-only, regular file, not a symlink or a special file.
std::optional<PrivateRtspCredentials> readPrivateRtspCredentials(const char* path);

}  // namespace rtsp_image_transport
#endif
