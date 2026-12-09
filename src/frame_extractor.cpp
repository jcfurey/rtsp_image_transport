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
#include "frame_extractor.h"

#include <cstring>

#include "frame_data.h"
#include "stream_client.h"
#include "streaming_error.h"

#include <rclcpp/logging.hpp>

#include <algorithm>
#include <cstdint>
#include <format>
#include <memory>

namespace rtsp_image_transport
{

namespace
{

const unsigned char MPEG_START_CODE[] = {0x00, 0x00, 0x00, 0x01};

/* Enough for 1080p key frames at sane bitrates; grown on demand for larger
   frames up to the maximum. */
constexpr std::size_t INITIAL_FRAME_BUFFER_SIZE = 262144;
constexpr std::size_t MAXIMUM_FRAME_BUFFER_SIZE = 16777216;

/* RTPSource keeps the RTP timestamp of the current packet protected, and its
   accessor private to MediaSubsession. Naming the member through a derived
   class yields an ordinary pointer to it, which is the only standard way to
   read it from outside; nothing is ever instantiated. */
struct RtpTimestampAccess : RTPSource
{
    static std::uint32_t current(const RTPSource& source)
    {
        return source.*(&RtpTimestampAccess::fCurPacketRTPTimestamp);
    }
};

std::size_t annexBPrefixSize(VideoCodec codec)
{
    return codec == VideoCodec::H264 || codec == VideoCodec::H265 ? sizeof(MPEG_START_CODE) : 0;
}

}

FrameExtractor* FrameExtractor::createNew(const std::weak_ptr<StreamClient>& stream_client, UsageEnvironment& env,
                                          MediaSubsession* subsession)
{
    return new FrameExtractor(stream_client, env, subsession);
}

FrameExtractor::FrameExtractor(const std::weak_ptr<StreamClient>& stream_client, UsageEnvironment& env,
                               MediaSubsession* subsession)
    : MediaSink(env), stream_client_(stream_client), subsession_(subsession),
      codec_(fromRTSPCodecName(subsession_->codecName())), nal_buffer_(INITIAL_FRAME_BUFFER_SIZE)
{
    if (codec_ == VideoCodec::Unknown)
        throw StreamingError(std::format("unsupported video codec {}", subsession->codecName()));
    if (codec_ == VideoCodec::H264 || codec_ == VideoCodec::H265)
    {
        /* Pass the out-of-band parameter-set NAL units before media data.
         * H.264 carries SPS/PPS together in sprop-parameter-sets, while
         * RFC 7798 gives H.265 distinct sprop-vps/sps/pps attributes. */
        auto append_parameter_sets = [this](char const* sprops)
        {
            if (!sprops || !*sprops)
                return;
            unsigned num_nals = 0;
            std::unique_ptr<SPropRecord[]> nals(parseSPropParameterSets(sprops, num_nals));
            for (unsigned i = 0; i < num_nals; ++i)
            {
                parameter_sets_.insert(parameter_sets_.end(), MPEG_START_CODE,
                                       MPEG_START_CODE + sizeof(MPEG_START_CODE));
                parameter_sets_.insert(parameter_sets_.end(), nals[i].sPropBytes,
                                       nals[i].sPropBytes + nals[i].sPropLength);
            }
        };

        if (codec_ == VideoCodec::H264)
        {
            append_parameter_sets(subsession->fmtp_spropparametersets());
        }
        else
        {
            append_parameter_sets(subsession->fmtp_spropvps());
            append_parameter_sets(subsession->fmtp_spropsps());
            append_parameter_sets(subsession->fmtp_sproppps());
        }
        if (parameter_sets_.size() > INITIAL_FRAME_BUFFER_SIZE)
            throw StreamingError("SDP parameter sets do not fit the frame buffer");
    }
    else if (codec_ == VideoCodec::MPEG4)
    {
        // Older cameras may announce their VOL only in the SDP config field.
        // Without it the decoder has no dimensions until an in-band repeat.
        const char* config = subsession->fmtp_config();
        if (config && *config)
        {
            if (std::strlen(config) > 2 * INITIAL_FRAME_BUFFER_SIZE)
                throw StreamingError("SDP MPEG-4 configuration exceeds the frame buffer");
            unsigned length = 0;
            std::unique_ptr<unsigned char[]> bytes(parseGeneralConfigStr(config, length));
            if (bytes && length)
                parameter_sets_.assign(bytes.get(), bytes.get() + length);
        }
    }
    access_unit_ = parameter_sets_;
}

VideoCodec FrameExtractor::codec() const
{
    return codec_;
}

Boolean FrameExtractor::continuePlaying()
{
    fSource->getNextFrame(nal_buffer_.data(), nal_buffer_.size(), newFrameCallback, this, sourceClosed, this);
    return True;
}

void FrameExtractor::finishAccessUnit(StreamClient& client)
{
    if (!have_picture_)
        return;
    if (discarding_access_unit_)
    {
        // A camera may supply its decoder configuration only in SDP.
        access_unit_ = parameter_sets_;
        discontinuity_pending_ = true;
    }
    else
    {
        if (!access_unit_.empty())
        {
            const rclcpp::Time stamp(presentation_time_.tv_sec, 1000ull * presentation_time_.tv_usec);
            auto frame = std::make_shared<FrameData>(access_unit_.data(), access_unit_.size(), stamp);
            frame->rtp_timestamp = rtp_timestamp_;
            frame->rtp_ssrc = ssrc_;
            frame->rtcp_synchronized = rtcp_synchronized_;
            frame->discontinuity = discontinuity_pending_;
            discontinuity_pending_ = false;
            client.receiveStreamData(codec_, subsession_, frame);
        }
        access_unit_.clear();
    }
    have_picture_ = false;
    discarding_access_unit_ = false;
    marker_pending_ = false;
}

void FrameExtractor::sourceClosed(void* obj)
{
    auto* self = static_cast<FrameExtractor*>(obj);
    self->source_closed_ = true;
    // onSourceClosure may destroy the sink. Unwind nested getNextFrame
    // callbacks before passing closure to the session.
    if (self->delivery_depth_ != 0)
        return;
    auto client = self->stream_client_.lock();
    if (client)
        self->finishAccessUnit(*client);
    MediaSink::onSourceClosure(obj);
}

void FrameExtractor::deliverFrame(unsigned frameSize, unsigned numTruncatedBytes, struct timeval presentationTime,
                                  unsigned durationInMicroseconds)
{
    // getNextFrame may deliver more NALs from the same marked aggregation
    // packet inline. Append them all before acting on its marker.
    auto client = stream_client_.lock();
    if (!client)
        return;
    ++delivery_depth_;
    deliverNalUnit(*client, frameSize, numTruncatedBytes, presentationTime);
    continuePlaying();
    if (--delivery_depth_ != 0)
        return;
    if (source_closed_)
        sourceClosed(this);
    else if (marker_pending_)
        finishAccessUnit(*client);
}

void FrameExtractor::deliverNalUnit(StreamClient& client, unsigned frameSize, unsigned numTruncatedBytes,
                                    struct timeval presentationTime)
{
    RTPSource* rtp = subsession_->rtpSource();
    const std::optional<std::uint32_t> timestamp = rtp ? std::optional{RtpTimestampAccess::current(*rtp)} : std::nullopt;
    const std::optional<std::uint32_t> ssrc = rtp ? std::optional{rtp->lastReceivedSSRC()} : std::nullopt;
    // RTCP may re-anchor presentation time in the middle of a picture.
    const bool same_picture = rtp ? timestamp == rtp_timestamp_ && ssrc == ssrc_
                                  : presentationTime.tv_sec == presentation_time_.tv_sec
                                    && presentationTime.tv_usec == presentation_time_.tv_usec;
    if (have_picture_ && !same_picture)
        finishAccessUnit(client);
    if (!have_picture_)
    {
        if (ssrc_ && ssrc && ssrc != ssrc_)
        {
            discontinuity_pending_ = true;
            access_unit_ = parameter_sets_;
        }
        if (!frameSize && !numTruncatedBytes)
            return;
        have_picture_ = true;
        presentation_time_ = presentationTime;
        rtp_timestamp_ = timestamp;
        ssrc_ = ssrc;
        rtcp_synchronized_ = rtp && rtp->hasBeenSynchronizedUsingRTCP();
    }
    marker_pending_ = rtp && rtp->curPacketMarkerBit();
    const std::size_t prefix_size = annexBPrefixSize(codec_);
    const std::size_t nal_size = prefix_size + frameSize;
    if (numTruncatedBytes || nal_size > MAXIMUM_FRAME_BUFFER_SIZE - access_unit_.size())
    {
        // Only the picture containing the failed NAL is lost. Keep consuming
        // its slices through the marker or timestamp boundary.
        discarding_access_unit_ = true;
        if (numTruncatedBytes && nal_buffer_.size() < MAXIMUM_FRAME_BUFFER_SIZE)
        {
            const std::size_t required = frameSize + std::min<std::size_t>(numTruncatedBytes, MAXIMUM_FRAME_BUFFER_SIZE);
            nal_buffer_.resize(std::min(MAXIMUM_FRAME_BUFFER_SIZE, std::max(required, 2 * nal_buffer_.size())));
        }
        else if (!warned_at_limit_)
        {
            warned_at_limit_ = true;
            RCLCPP_WARN(client.logger_, "[%s] dropping video pictures larger than %zu bytes",
                        client.topicName().c_str(), MAXIMUM_FRAME_BUFFER_SIZE);
        }
    }
    if (!discarding_access_unit_ && frameSize)
    {
        const std::size_t required = access_unit_.size() + nal_size;
        if (required > access_unit_.capacity())
            access_unit_.reserve(std::min(MAXIMUM_FRAME_BUFFER_SIZE, std::max(required, 2 * access_unit_.capacity())));
        access_unit_.insert(access_unit_.end(), MPEG_START_CODE, MPEG_START_CODE + prefix_size);
        access_unit_.insert(access_unit_.end(), nal_buffer_.begin(), nal_buffer_.begin() + frameSize);
    }
}

void FrameExtractor::newFrameCallback(void* obj, unsigned frameSize, unsigned numTruncatedBytes,
                                      struct timeval presentationTime, unsigned durationInMicroseconds)
{
    FrameExtractor* self = static_cast<FrameExtractor*>(obj);
    self->deliverFrame(frameSize, numTruncatedBytes, presentationTime, durationInMicroseconds);
}

}  // namespace rtsp_image_transport
