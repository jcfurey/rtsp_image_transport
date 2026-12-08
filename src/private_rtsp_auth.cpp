// SPDX-License-Identifier: Apache-2.0
#include "private_rtsp_auth.h"

#include <array>
#include <cerrno>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace rtsp_image_transport
{

bool matchesPrivateRtspUrl(std::string_view url, std::string_view exact_url,
                           std::string_view numbered_base, char last_digit) noexcept
{
    if (!exact_url.empty() && url == exact_url)
        return true;
    return !numbered_base.empty() && url.size() == numbered_base.size() + 1 &&
           url.starts_with(numbered_base) && url.back() >= '0' && url.back() <= last_digit;
}

std::optional<PrivateRtspCredentials> readPrivateRtspCredentials(const char* path)
{
    if (!path || !*path)
        return {};
    // Check the opened inode, avoiding a check/open race. O_NONBLOCK also
    // prevents a special file from blocking the Live555 event loop on open.
    const int fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
    if (fd < 0)
        return {};
    struct CloseFd
    {
        int fd;
        ~CloseFd() { close(fd); }
    } guard{fd};
    struct stat st {};
    if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_uid != geteuid() ||
        (st.st_mode & 0077) != 0 || st.st_size <= 0 || st.st_size > 4096)
        return {};

    std::array<char, 4097> buffer{};
    std::size_t size = 0;
    while (size < buffer.size())
    {
        const ssize_t n = read(fd, buffer.data() + size, buffer.size() - size);
        if (n < 0 && errno == EINTR)
            continue;
        if (n < 0)
            return {};
        if (n == 0)
            break;
        size += static_cast<std::size_t>(n);
    }
    if (size > 4096)
        return {};
    std::string_view content(buffer.data(), size);
    if (content.find('\0') != std::string_view::npos)
        return {};
    if (content.ends_with('\n'))
        content.remove_suffix(1);
    const auto split = content.find('\n');
    if (split == std::string_view::npos || content.find('\n', split + 1) != std::string_view::npos)
        return {};
    auto username = content.substr(0, split);
    auto password = content.substr(split + 1);
    if (username.ends_with('\r'))
        username.remove_suffix(1);
    if (password.ends_with('\r'))
        password.remove_suffix(1);
    if (username.empty() || password.empty() ||
        username.find('\r') != std::string_view::npos || password.find('\r') != std::string_view::npos)
        return {};
    return PrivateRtspCredentials{std::string(username), std::string(password)};
}

}  // namespace rtsp_image_transport
