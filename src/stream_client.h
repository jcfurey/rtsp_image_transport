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
#ifndef RTSP_IMAGE_TRANSPORT_STREAM_CLIENT_H_
#define RTSP_IMAGE_TRANSPORT_STREAM_CLIENT_H_

#include "event_loop.h"
#include "frame_data.h"
#include "video_codec.h"

#include <BasicUsageEnvironment.hh>
#include <liveMedia.hh>
#include <rclcpp/logger.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

namespace rtsp_image_transport
{

class Live555Client;
class FrameExtractor;
class StreamingError;

/* The kernel default receive buffer (net.core.rmem_default, typically 208 kB)
   holds well under a frame of HD video, so a burst of RTP packets for one
   access unit can overrun it before the Live555 loop drains the socket. Every
   datagram lost that way costs a slice, and the macroblocks it carried stay
   unwritten. 2 MB covers a 4K intra frame with room to spare. */
inline constexpr unsigned DEFAULT_RTP_BUFFER_SIZE = 2u * 1024u * 1024u;

class StreamClient : public std::enable_shared_from_this<StreamClient>
{
    friend class Live555Client;
    friend class FrameExtractor;

public:
    using SubsessionStartedHandler = std::function<void(VideoCodec codec, MediaSubsession* subsession)>;
    using SubsessionFinishedHandler = std::function<void(MediaSubsession*)>;
    using SessionFailedHandler = std::function<void(int code, const std::string& message)>;
    using SessionReadyHandler = std::function<void()>;
    using SessionStartedHandler = std::function<void()>;
    using SessionFinishedHandler = std::function<void()>;
    using SessionTimeoutHandler = std::function<void()>;
    using ReceiveStreamDataHandler =
        std::function<void(VideoCodec codec, MediaSubsession* subsession, const FrameDataPtr&)>;

    ~StreamClient();
    StreamClient(const StreamClient&) = delete;
    StreamClient(StreamClient&&) = delete;
    StreamClient& operator=(const StreamClient&) = delete;
    StreamClient& operator=(StreamClient&&) = delete;
    VideoCodec codec() const noexcept;
    std::string url() const noexcept;
    std::string topicName() const noexcept;
    const rclcpp::Logger& logger() const noexcept;
    std::size_t videoSubsession() const noexcept;
    void connect();
    void disconnect();
    void setVideoSubsession(std::size_t index) noexcept;
    /* Carry RTP interleaved over the established RTSP TCP connection instead of
       over its own UDP sockets. Takes effect on the next connect(). */
    void setRtpOverTcp(bool enable) noexcept;
    bool rtpOverTcp() const noexcept;
    /* Requested SO_RCVBUF for the RTP socket, in bytes. Ignored when RTP runs
       over TCP, which has no socket of its own. 0 keeps the system default. */
    void setRtpBufferSize(unsigned bytes) noexcept;
    unsigned rtpBufferSize() const noexcept;
    // UDP only. An unset window preserves the installed Live555 default.
    void setRtpReorderWindowUs(std::optional<unsigned> window) noexcept;
    std::optional<unsigned> rtpReorderWindowUs() const noexcept;
    void setSessionTimeout(const std::chrono::milliseconds& timeout) noexcept;
    void setSubsessionStartedHandler(SubsessionStartedHandler handler) noexcept;
    void setSubsessionFinishedHandler(SubsessionFinishedHandler handler) noexcept;
    void setSessionFailedHandler(SessionFailedHandler handler) noexcept;
    void setSessionReadyHandler(SessionReadyHandler handler) noexcept;
    void setSessionStartedHandler(SessionStartedHandler handler) noexcept;
    void setSessionFinishedHandler(SessionFinishedHandler handler) noexcept;
    void setSessionTimeoutHandler(SessionTimeoutHandler handler) noexcept;
    void setReceiveStreamDataHandler(ReceiveStreamDataHandler handler) noexcept;

    static std::shared_ptr<StreamClient>
    create(const std::string& topic_name, const std::string& url,
           const rclcpp::Logger& logger = rclcpp::get_logger("StreamClient")) noexcept;

protected:
    void subsessionStarted(VideoCodec codec, MediaSubsession* subsession);
    void subsessionFinished(MediaSubsession* subsession);
    void sessionFailed(int code, const std::string& message);
    void sessionReady();
    void sessionStarted();
    void sessionFinished();
    void sessionTimeout();
    void receiveStreamData(VideoCodec codec, MediaSubsession* subsession, const FrameDataPtr& data);

private:
    StreamClient(const std::string& topic_name, const std::string& url, const rclcpp::Logger& logger) noexcept;

    std::string topic_name_, url_;
    rclcpp::Logger logger_;
    /* Written from the Live555 event loop thread, read by the plugin thread */
    std::atomic<VideoCodec> codec_;
    std::size_t video_subsession_;
    bool rtp_over_tcp_;
    unsigned rtp_buffer_size_;
    std::optional<unsigned> rtp_reorder_window_us_;
    bool retried_on_454_error_;
    std::chrono::milliseconds timeout_;
    mutable std::mutex client_mutex_;

    SubsessionStartedHandler subsession_started_handler_;
    SubsessionFinishedHandler subsession_finished_handler_;
    SessionFailedHandler session_failed_handler_;
    SessionReadyHandler session_ready_handler_;
    SessionStartedHandler session_started_handler_;
    SessionFinishedHandler session_finished_handler_;
    SessionTimeoutHandler session_timeout_handler_;
    ReceiveStreamDataHandler receive_stream_data_handler_;
    /* Outlives this object when a Live555 callback happens to hold the last
       reference to it; see EventLoop. */
    std::shared_ptr<EventLoop> loop_;
    Live555Client* client_;
};

}  // namespace rtsp_image_transport

#endif
