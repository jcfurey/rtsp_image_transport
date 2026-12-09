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
#include "stream_encoder.h"

#include "log_level.h"
#include "streaming_error.h"

#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <format>
#include <limits>

extern "C"
{
#include <libavformat/avformat.h>
#include <libavutil/opt.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}

#include <rclcpp/logging.hpp>

#include <map>
#include <vector>

namespace rtsp_image_transport
{

namespace
{

/* Anything longer than this between two images is treated as a discontinuity
   rather than as real elapsed time. */
constexpr double MAX_FRAME_GAP_SECONDS = 5.0;

/* The VBV buffer bounds how far a single picture may exceed its share of the
   bitrate, and so how long the packets of one frame occupy the link — latency
   a receiver cannot buffer its way out of. A quarter second is the usual
   low-latency compromise: tight enough that no frame stalls the link for long,
   loose enough that a key frame is not crushed.

   Deriving it from the bitrate matters because setBitrate() is called after
   the context is set up. It used to leave rc_buffer_size at twice the default
   1 Mbit/s, so the VBV was 2 Mbit whatever the stream was actually configured
   for: ten seconds of buffer at 200 kbit/s, and nothing like the intended two
   seconds at 8 Mbit/s. */
std::int64_t vbvBufferSize(std::int64_t bit_rate)
{
    return std::max<std::int64_t>(bit_rate / 4, 16384);
}

bool set_codec_option(std::shared_ptr<AVCodecContext> ctx, const std::string& option, const std::string& value,
                      bool silent = false, const rclcpp::Logger& logger = rclcpp::get_logger("ffmpeg"))
{
    int result = av_opt_set(ctx->priv_data, option.c_str(), value.c_str(), 0);
    if (result != 0 && !silent)
        RCLCPP_WARN(logger, "[%s] cannot set codec option %s=\"%s\"", ctx->codec->name, option.c_str(), value.c_str());
    return result == 0;
}

bool set_codec_option(std::shared_ptr<AVCodecContext> ctx, const std::string& option, int value, bool silent = false,
                      const rclcpp::Logger& logger = rclcpp::get_logger("ffmpeg"))
{
    int result = av_opt_set_int(ctx->priv_data, option.c_str(), value, 0);
    if (result != 0 && !silent)
        RCLCPP_WARN(logger, "[%s] cannot set codec option %s=%d", ctx->codec->name, option.c_str(), value);
    return result == 0;
}

bool has_codec_option(const std::shared_ptr<AVCodecContext>& ctx, const char* option)
{
    return ctx && ctx->priv_data && av_opt_find(ctx->priv_data, option, nullptr, 0, 0) != nullptr;
}

void free_context(AVCodecContext* ctx)
{
    avcodec_free_context(&ctx);
}

void free_frame(AVFrame* frame)
{
    av_frame_free(&frame);
}

void free_packet(AVPacket* packet)
{
    av_packet_free(&packet);
}

#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
AVPixelFormat getVAAPIFormat(AVCodecContext* ctx, const AVPixelFormat* formats)
{
    for (const AVPixelFormat* p = formats; *p != AV_PIX_FMT_NONE; ++p)
    {
        if (*p == AV_PIX_FMT_VAAPI)
            return *p;
    }
    return AV_PIX_FMT_NONE;
}

void free_buffer(AVBufferRef* buffer)
{
    av_buffer_unref(&buffer);
}
#endif

AVPixelFormat toAVPixelFormat(const sensor_msgs::msg::Image& image)
{
    if (image.encoding == sensor_msgs::image_encodings::BGR8)
        return AV_PIX_FMT_BGR24;
    if (image.encoding == sensor_msgs::image_encodings::RGB8)
        return AV_PIX_FMT_RGB24;
    if (image.encoding == sensor_msgs::image_encodings::RGBA8)
        return AV_PIX_FMT_RGBA;
    if (image.encoding == sensor_msgs::image_encodings::BGRA8)
        return AV_PIX_FMT_BGRA;
    if (image.encoding == sensor_msgs::image_encodings::MONO8)
        return AV_PIX_FMT_GRAY8;
    if (image.encoding == sensor_msgs::image_encodings::RGB16)
        return image.is_bigendian ? AV_PIX_FMT_RGB48BE : AV_PIX_FMT_RGB48LE;
    if (image.encoding == sensor_msgs::image_encodings::BGR16)
        return image.is_bigendian ? AV_PIX_FMT_BGR48BE : AV_PIX_FMT_BGR48LE;
    if (image.encoding == sensor_msgs::image_encodings::RGBA16)
        return image.is_bigendian ? AV_PIX_FMT_RGBA64BE : AV_PIX_FMT_RGBA64LE;
    if (image.encoding == sensor_msgs::image_encodings::BGRA16)
        return image.is_bigendian ? AV_PIX_FMT_BGRA64BE : AV_PIX_FMT_BGRA64LE;
    if (image.encoding == sensor_msgs::image_encodings::MONO16)
        return image.is_bigendian ? AV_PIX_FMT_GRAY16BE : AV_PIX_FMT_GRAY16LE;
    if (image.encoding == sensor_msgs::image_encodings::UYVY)
        return AV_PIX_FMT_UYVY422;
    if (image.encoding == sensor_msgs::image_encodings::YUV422)
        return AV_PIX_FMT_UYVY422;
    if (image.encoding == sensor_msgs::image_encodings::BAYER_RGGB8)
        return AV_PIX_FMT_BAYER_RGGB8;
    if (image.encoding == sensor_msgs::image_encodings::BAYER_BGGR8)
        return AV_PIX_FMT_BAYER_BGGR8;
    if (image.encoding == sensor_msgs::image_encodings::BAYER_GBRG8)
        return AV_PIX_FMT_BAYER_GBRG8;
    if (image.encoding == sensor_msgs::image_encodings::BAYER_GRBG8)
        return AV_PIX_FMT_BAYER_GRBG8;
    if (image.encoding == sensor_msgs::image_encodings::YUYV)
        return AV_PIX_FMT_YUYV422;
    if (image.encoding == sensor_msgs::image_encodings::YUV422_YUY2)
        return AV_PIX_FMT_YUYV422;
    // Jazzy lacks the NV12 constant; the image encoding string is still "nv12".
    if (image.encoding == "nv12")
        return AV_PIX_FMT_NV12;
    if (image.encoding == sensor_msgs::image_encodings::NV21)
        return AV_PIX_FMT_NV21;
    if (image.encoding == sensor_msgs::image_encodings::NV24)
        return AV_PIX_FMT_NV24;
    if (image.encoding == sensor_msgs::image_encodings::BAYER_RGGB16)
        return image.is_bigendian ? AV_PIX_FMT_BAYER_RGGB16BE : AV_PIX_FMT_BAYER_RGGB16LE;
    if (image.encoding == sensor_msgs::image_encodings::BAYER_BGGR16)
        return image.is_bigendian ? AV_PIX_FMT_BAYER_BGGR16BE : AV_PIX_FMT_BAYER_BGGR16LE;
    if (image.encoding == sensor_msgs::image_encodings::BAYER_GBRG16)
        return image.is_bigendian ? AV_PIX_FMT_BAYER_GBRG16BE : AV_PIX_FMT_BAYER_GBRG16LE;
    if (image.encoding == sensor_msgs::image_encodings::BAYER_GRBG16)
        return image.is_bigendian ? AV_PIX_FMT_BAYER_GRBG16BE : AV_PIX_FMT_BAYER_GRBG16LE;
    return AV_PIX_FMT_NONE;
}

/* Finds the next Annex B start code at or after `offset`. The four byte form is
   reported in preference to the three byte one, so the leading zero is consumed
   with the start code instead of being left at the end of the previous NAL
   unit. */
bool scanForStartCode(const unsigned char* data, std::size_t length, std::size_t offset, std::size_t& start_code_pos,
                      std::size_t& start_code_length)
{
    for (std::size_t i = offset; i + 2 < length; ++i)
    {
        if (data[i] != 0x00 || data[i + 1] != 0x00)
            continue;
        if (data[i + 2] == 0x01)
        {
            start_code_pos = i;
            start_code_length = 3;
            return true;
        }
        if (data[i + 2] == 0x00 && i + 3 < length && data[i + 3] == 0x01)
        {
            start_code_pos = i;
            start_code_length = 4;
            return true;
        }
    }
    return false;
}

template<class FrameContainer>
std::size_t splitNALs(FrameContainer& output, const unsigned char* data, std::size_t length, const rclcpp::Time& stamp)
{
    std::size_t nal_start, sc_len, nal_end = 0, count = 0;
    if (!scanForStartCode(data, length, 0, nal_start, sc_len))
    {
        /* No Annex B framing: hand the packet over unchanged rather than
           silently dropping it */
        if (length == 0)
            return 0;
        output.push_back(std::make_shared<FrameData>(data, length, stamp));
        return 1;
    }
    nal_start += sc_len;
    while (scanForStartCode(data, length, nal_start, nal_end, sc_len))
    {
        output.push_back(std::make_shared<FrameData>(data + nal_start, nal_end - nal_start, stamp));
        nal_start = nal_end + sc_len;
        count++;
    }
    output.push_back(std::make_shared<FrameData>(data + nal_start, length - nal_start, stamp));
    return count + 1;
}

const std::map<VideoCodec, std::vector<std::string>> FFMPEG_ENCODERS{
    {VideoCodec::H264, {"h264_vaapi", "h264_qsv", "h264_nvenc", "h264_vulkan", "h264_omx", "libx264", "h264"}},
    {VideoCodec::H265, {"hevc_vaapi", "hevc_qsv", "hevc_nvenc", "hevc_vulkan", "libx265", "h265"}},
    /* No hardware entry: neither VAAPI nor Quick Sync encodes MPEG-4 Part 2,
       and the mjpeg_vaapi/mjpeg_qsv that used to head this list are MJPEG
       encoders. They open perfectly well on a machine with an iGPU, so with
       use_hw_encoder the publisher produced MJPEG and announced it as MPEG-4. */
    {VideoCodec::MPEG4, {"mpeg4_omx", "libxvid", "mpeg4"}},
    {VideoCodec::VP8, {"vp8_vaapi", "vp8_qsv", "libvpx", "vp8"}},
    {VideoCodec::VP9, {"vp9_vaapi", "vp9_qsv", "libvpx-vp9", "vp9"}},
    {VideoCodec::AV1, {"av1_vaapi", "av1_qsv", "av1_nvenc", "librav1e", "libaom-av1"}}};

}  // namespace

std::vector<std::string> StreamEncoder::candidateEncoderNames(VideoCodec codec)
{
    auto entry = FFMPEG_ENCODERS.find(codec);
    return entry == FFMPEG_ENCODERS.end() ? std::vector<std::string>() : entry->second;
}

StreamEncoder::StreamEncoder(VideoCodec codec, bool use_hw_encoder, const rclcpp::Logger& logger)
    : logger_(logger), codec_(codec), initialized_(false), is_vaapi_(false),
#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
      hw_device_ctx_(nullptr), hw_frames_ctx_(nullptr),
#endif
      last_pixel_format_(AV_PIX_FMT_NONE), last_pts_(-1)
{
    auto encoders = FFMPEG_ENCODERS.find(codec);
    if (encoders == FFMPEG_ENCODERS.end())
        throw StreamingError(std::format("no encoder support available for {}", videoCodecName(codec)));
    for (const std::string& codec_name : encoders->second)
    {
        if (!use_hw_encoder && codec_name.find("_") != std::string::npos)
            continue;
        const AVCodec* encoder = nullptr;
        try
        {
            encoder = avcodec_find_encoder_by_name(codec_name.c_str());
            if (encoder)
            {
                /* Setup encoder to see if it actually works */
                RCLCPP_DEBUG(logger_, "[%s] attempting to initialize encoder", codec_name.c_str());
                {
                    TemporaryAvLogLevel ll(AV_LOG_PANIC);
                    setupEncoder(encoder, true);
                    openEncoder(640, 480);
                }
                /* Encoder seems fine, now initialize it for real */
                setupEncoder(encoder, false);
                break;
            }
            else
            {
                RCLCPP_DEBUG(logger_, "[%s] not available in your FFmpeg library", codec_name.c_str());
            }
        }
        catch (const std::exception& e)
        {
            ctx_.reset();
#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
            hw_device_.reset();
            hw_frames_.reset();
#endif
            RCLCPP_DEBUG(logger_, "[%s] %s", encoder ? encoder->name : "(nullptr)", e.what());
        }
    }
    if (!ctx_)
        throw StreamingError(std::format("no usable encoder available for {}", videoCodecName(codec)));
}

void StreamEncoder::setupEncoder(const AVCodec* encoder, bool silent)
{
    ctx_.reset();
#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
    hw_device_.reset();
    hw_frames_.reset();
#endif
    is_vaapi_ = strstr(encoder->name, "vaapi") != nullptr;
    if (is_vaapi_)
    {
#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
        char errbuf[80];
        AVBufferRef* device;
        int result;
        if ((result = av_hwdevice_ctx_create(&device, AV_HWDEVICE_TYPE_VAAPI, "/dev/dri/renderD128", nullptr, 0)) != 0)
            throw StreamingError(std::format("failed to allocate VAAPI device context: {}",
                                             av_make_error_string(errbuf, sizeof(errbuf), result)));
        hw_device_.reset(device, free_buffer);
        hw_device_ctx_ = reinterpret_cast<AVHWDeviceContext*>(hw_device_->data);
#else
        throw StreamingError("FFmpeg library lacks hwframe support for VAAPI");
#endif
    }
    ctx_.reset(avcodec_alloc_context3(encoder), free_context);
    if (!ctx_)
        throw StreamingError("failed to initialize encoder context");
    ctx_->log_level_offset = 8;  // Turn errors into warnings
    ctx_->time_base = AVRational{1, 300};
    ctx_->gop_size = 30;
    ctx_->bit_rate = 1000000;  // 1MBit/s
    ctx_->framerate = AVRational{30, 1};
    ctx_->rc_min_rate = 0;
    ctx_->rc_max_rate = ctx_->bit_rate;
    ctx_->rc_buffer_size = vbvBufferSize(ctx_->bit_rate);
    ctx_->flags &= ~AV_CODEC_FLAG_GLOBAL_HEADER;
    ctx_->flags |= AV_CODEC_FLAG_CLOSED_GOP;
    if (codec_ == VideoCodec::H264 || codec_ == VideoCodec::H265)
    {
        set_codec_option(ctx_, "profile", "main", silent, logger_);
        if (strstr(encoder->name, "nvenc"))
        {
            /* p1 with the low-latency tuning is what FFmpeg expands the
               deprecated llhp alias to, without the deprecation warning.
               Builds older than the SDK 10 presets still take llhp. */
            if (set_codec_option(ctx_, "preset", "p1", true, logger_))
                set_codec_option(ctx_, "tune", "ll", silent, logger_);
            else
                set_codec_option(ctx_, "preset", "llhp", silent, logger_);
            set_codec_option(ctx_, "zerolatency", 1, silent, logger_);
            // Zero reordering does not disable FFmpeg's separate async output
            // queue. Release ready bitstreams without waiting for future frames.
            set_codec_option(ctx_, "delay", 0, silent, logger_);
        }
        else if (strstr(encoder->name, "x26"))
        {
            set_codec_option(ctx_, "preset", "fast", silent, logger_);
            set_codec_option(ctx_, "tune", "zerolatency", silent, logger_);
        }
        else if (strstr(encoder->name, "qsv"))
        {
            set_codec_option(ctx_, "look_ahead", "0", silent, logger_);
            set_codec_option(ctx_, "preset", "fast", silent, logger_);
            /* Quick Sync queues four frames by default, which is four frames
               of latency. It has no "tune" option; setting one only logged a
               warning on every encoder start. */
            set_codec_option(ctx_, "async_depth", 1, silent, logger_);
        }
        if (is_vaapi_)
        {
            // set_codec_option(ctx_, "rc_mode", "CQP", silent, logger_);
            ctx_->global_quality = 20;
            set_codec_option(ctx_, "async_depth", 1, silent, logger_);
        }
    }
    if (codec_ == VideoCodec::H264)
    {
        if (strstr(encoder->name, "x264"))
            set_codec_option(ctx_, "b-pyramid", 0, silent, logger_);
    }
    if (codec_ == VideoCodec::VP8 || codec_ == VideoCodec::VP9)
    {
        if (strstr(encoder->name, "vpx"))
        {
            set_codec_option(ctx_, "deadline", "realtime", silent, logger_);
            /* libvpx looks ahead 25 frames by default for VP9, which holds back
               the first packet by most of a second at 30 Hz. */
            set_codec_option(ctx_, "lag-in-frames", 0, silent, logger_);
        }
    }
    if (codec_ == VideoCodec::AV1)
    {
        /* Each AV1 encoder spells its speed control differently, and all of
           them default to buffering a lookahead window we cannot afford. */
        set_codec_option(ctx_, "speed", 10, silent, logger_);
        set_codec_option(ctx_, "usage", "realtime", silent, logger_);
        set_codec_option(ctx_, "cpu-used", 8, silent, logger_);
        set_codec_option(ctx_, "lag-in-frames", 0, silent, logger_);
        set_codec_option(ctx_, "low_latency", 1, silent, logger_);
    }
    if (codec_ == VideoCodec::MPEG4)
    {
        ctx_->max_b_frames = 0;
        ctx_->trellis = 1;
    }
    ctx_->flags |= AV_CODEC_FLAG_LOW_DELAY;
}

void StreamEncoder::setBitrate(unsigned long bit_rate)
{
    if (initialized_)
        throw StreamingError("cannot modify bitrate after encoding has started");
    ctx_->bit_rate = bit_rate;
    ctx_->rc_max_rate = bit_rate;
    ctx_->rc_buffer_size = vbvBufferSize(bit_rate);
}

void StreamEncoder::setFramerate(unsigned fps)
{
    if (initialized_)
        throw StreamingError("cannot modify frame rate after encoding has started");
    ctx_->gop_size = fps;
    ctx_->framerate = AVRational{static_cast<int>(fps), 1};
}

void StreamEncoder::setKeyframeInterval(unsigned frames)
{
    if (initialized_)
        throw StreamingError("cannot modify the key frame interval after encoding has started");
    if (frames == 0)
    {
        /* Back to the frame-rate-derived default: one key frame a second. */
        ctx_->gop_size = ctx_->framerate.num > 0 ? ctx_->framerate.num / std::max(1, ctx_->framerate.den) : 30;
        return;
    }
    ctx_->gop_size = static_cast<int>(frames);
}

bool StreamEncoder::setIntraRefresh(bool enable)
{
    if (initialized_)
        throw StreamingError("cannot modify intra refresh after encoding has started");
    if (!enable)
        return true;
    const char* name = ctx_->codec ? ctx_->codec->name : "";
    bool applied = false;

    /* Most encoders, including x264 and NVENC, expose the common spelling.
       x265 accepts it through its parameter dictionary, while QSV exposes the
       native oneVPL controls instead. Probe the actual AVOptions rather than
       inferring support from the encoder name: VAAPI, for example, has no
       intra-refresh control in current FFmpeg builds. */
    if (strstr(name, "x265") && has_codec_option(ctx_, "x265-params"))
    {
        applied = set_codec_option(ctx_, "x265-params", "intra-refresh=1:ref=1", false, logger_);
    }
    else if (strstr(name, "qsv") && has_codec_option(ctx_, "int_ref_type")
             && has_codec_option(ctx_, "int_ref_cycle_size"))
    {
        /* Set the inert cycle length first, so a surprising failure in the
           type control cannot leave a half-enabled refresh behind. */
        applied = set_codec_option(ctx_, "int_ref_cycle_size", std::max(1, ctx_->gop_size), false, logger_)
                  && set_codec_option(ctx_, "int_ref_type", 1, false, logger_);
    }
    else if (has_codec_option(ctx_, "intra-refresh"))
    {
        applied = set_codec_option(ctx_, "intra-refresh", 1, false, logger_);
    }
    if (!applied)
    {
        RCLCPP_WARN(logger_, "[%s] has no usable intra refresh; keeping periodic key frames", name);
        return false;
    }

    /* x264 refuses intra refresh with more than one reference frame, and says
       so only as a log line while carrying on without it — so the setting
       looks applied and is not. One reference is the right answer here anyway:
       a rolling refresh only guarantees recovery if nothing reaches back
       further than the sweep. */
    ctx_->refs = 1;
    ctx_->max_b_frames = 0;
    /* A closed GOP is a statement about boundaries between groups, and a
       rolling refresh has none. */
    ctx_->flags &= ~AV_CODEC_FLAG_CLOSED_GOP;
    return true;
}

void StreamEncoder::setPackageSizeHint(unsigned size)
{
    if (initialized_)
        throw StreamingError("cannot modify package size hint after encoding has started");
    if (codec_ == VideoCodec::H264 && strstr(ctx_->codec->name, "x264"))
    {
        set_codec_option(ctx_, "slice-max-size", size, false, logger_);
    }
}

void StreamEncoder::openEncoder(int width, int height)
{
    int result;
    char errbuf[80];

    ctx_->width = width;
    ctx_->height = height;
#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
    if (is_vaapi_)
    {
        AVBufferRef* frames = av_hwframe_ctx_alloc(hw_device_.get());
        if (!frames)
            throw StreamingError("failed to allocate VAAPI frame buffer");
        hw_frames_.reset(frames, free_buffer);
        hw_frames_ctx_ = reinterpret_cast<AVHWFramesContext*>(hw_frames_->data);
        hw_frames_ctx_->format = AV_PIX_FMT_VAAPI;
        hw_frames_ctx_->sw_format = AV_PIX_FMT_NV12;
        hw_frames_ctx_->width = width;
        hw_frames_ctx_->height = height;
        hw_frames_ctx_->initial_pool_size = 10;
        if ((result = av_hwframe_ctx_init(hw_frames_.get())) != 0)
        {
            throw StreamingError(std::format("failed to initialize VAAPI frame buffer: {}",
                                             av_make_error_string(errbuf, sizeof(errbuf), result)));
        }
        ctx_->hw_frames_ctx = av_buffer_ref(hw_frames_.get());
        ctx_->get_format = getVAAPIFormat;
        ctx_->pix_fmt = AV_PIX_FMT_VAAPI;
    }
    else
    {
        ctx_->pix_fmt = strstr(ctx_->codec->name, "qsv") ? AV_PIX_FMT_NV12 : AV_PIX_FMT_YUV420P;
    }
#else
    ctx_->pix_fmt = AV_PIX_FMT_YUV420P;
#endif
    if ((result = avcodec_open2(ctx_.get(), nullptr, 0)) != 0)
    {
        throw StreamingError(
            std::format("failed to open encoder: {}", av_make_error_string(errbuf, sizeof(errbuf), result)));
    }
}

std::size_t StreamEncoder::encodeVideo(const sensor_msgs::msg::Image& image)
{
    int result;
    // Validate before opening the codec or letting swscale read the message.
    // ROS step includes row padding; semiplanar YUV also needs a chroma plane.
    const AVPixelFormat av_format = toAVPixelFormat(image);
    if (av_format == AV_PIX_FMT_NONE)
        throw InvalidImageError(std::format("unsupported image format {}", image.encoding));
    /* The H.264, H.265 and MPEG-4 encoders refuse to open for an odd size of
       4:2:0 input. Rejecting the image here keeps that a dropped frame rather
       than an encoder failure, which disabled hardware encoding and was
       retried and logged every second. libvpx and AV1 cope with odd sizes. */
    if ((codec_ == VideoCodec::H264 || codec_ == VideoCodec::H265 || codec_ == VideoCodec::MPEG4) &&
        (image.width % 2 != 0 || image.height % 2 != 0))
        throw InvalidImageError(std::format("{}x{} images cannot be encoded; width and height must be even",
                                            image.width, image.height));
    if (av_image_check_size(image.width, image.height, 0, nullptr) < 0 ||
        image.step > static_cast<unsigned>(std::numeric_limits<int>::max()))
        throw InvalidImageError("invalid image dimensions or row stride");
    int input_linesize[4] = {};
    if (av_image_fill_linesizes(input_linesize, av_format, image.width) < 0 ||
        image.step < static_cast<unsigned>(input_linesize[0]))
        throw InvalidImageError("image step is smaller than a pixel row");
    input_linesize[0] = static_cast<int>(image.step);
    if (av_format == AV_PIX_FMT_NV12 || av_format == AV_PIX_FMT_NV21)
    {
        if (image.step < static_cast<unsigned>(input_linesize[1]))
            throw InvalidImageError("image step is smaller than a chroma row");
        input_linesize[1] = input_linesize[0];
    }
    else if (av_format == AV_PIX_FMT_NV24)
    {
        if (image.step > static_cast<unsigned>(std::numeric_limits<int>::max() / 2))
            throw InvalidImageError("invalid NV24 chroma stride");
        input_linesize[1] = 2 * input_linesize[0];
    }
    uint8_t* planes[4] = {};
    const int required = av_image_fill_pointers(planes, av_format, image.height, nullptr, input_linesize);
    if (required < 0 || image.data.size() < static_cast<std::size_t>(required))
        throw InvalidImageError("image data is shorter than its dimensions, stride and pixel format require");
    av_image_fill_pointers(planes, av_format, image.height, const_cast<uint8_t*>(image.data.data()),
                           input_linesize);
    const uint8_t* input_data[4] = {planes[0], planes[1], planes[2], planes[3]};
    const rclcpp::Time stamp(image.header.stamp);
    if (!initialized_)
    {
        openEncoder(image.width, image.height);
        sw_frm_.reset(av_frame_alloc(), free_frame);
        if (!sw_frm_)
            throw StreamingError("failed to allocate software encoding frame");
#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
        if (is_vaapi_)
        {
            hw_frm_.reset(av_frame_alloc(), free_frame);
            if (!hw_frm_ || av_hwframe_get_buffer(hw_frames_.get(), hw_frm_.get(), 0) != 0)
                throw StreamingError("failed to allocate HW frame from VAAPI frame buffer");
        }
#endif
        pkt_.reset(av_packet_alloc(), free_packet);
        if (!pkt_)
            throw StreamingError("failed to allocate encoded packet");
        last_ts_ = rclcpp::Time(image.header.stamp);
        last_pts_ = -1;
        access_units_.clear();
        pending_inputs_.clear();
        last_pixel_format_ = AV_PIX_FMT_NONE;
        initialized_ = true;
    }
    if (image.width != static_cast<unsigned>(ctx_->width) || image.height != static_cast<unsigned>(ctx_->height))
        throw StreamingError("image size changed unexpectedly");

    /* Allocated once and reused: a fresh buffer per image was a multi-megabyte
       malloc and free on every frame. The encoder may still hold a reference
       to the previous picture, in which case make_writable() gives this frame
       new storage and leaves the old one to the encoder. */
    if (!sw_frm_->buf[0])
    {
        sw_frm_->width = image.width;
        sw_frm_->height = image.height;
#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
        sw_frm_->format = is_vaapi_ ? hw_frames_ctx_->sw_format : ctx_->pix_fmt;
#else
        sw_frm_->format = ctx_->pix_fmt;
#endif
        if (av_frame_get_buffer(sw_frm_.get(), 0) != 0)
            throw StreamingError("failed to allocate encoding frame buffer");
    }
    else if (av_frame_make_writable(sw_frm_.get()) < 0)
    {
        throw StreamingError("failed to allocate encoding frame buffer");
    }

    if (!sws_ || av_format != last_pixel_format_)
    {
        sws_.reset(sws_getContext(image.width, image.height, av_format, image.width, image.height,
                                  AVPixelFormat(sw_frm_->format), SWS_FAST_BILINEAR, nullptr, nullptr, nullptr),
                   sws_freeContext);
        last_pixel_format_ = av_format;
        if (!sws_)
            throw EncodingError(std::format("cannot convert {} images to the pixel format of the encoder",
                                            image.encoding));
    }
    if (sws_scale(sws_.get(), input_data, input_linesize, 0, image.height, sw_frm_->data, sw_frm_->linesize) !=
        static_cast<int>(image.height))
        throw EncodingError("failed to convert image to the encoder pixel format");

    AVFrame* encoder_input = sw_frm_.get();
#ifdef FFMPEG_HAS_HWFRAME_SUPPORT
    if (is_vaapi_)
    {
        /* A fresh surface from the pool for every picture, as FFmpeg's own
           VAAPI encoding example does. make_writable() on a surface the
           encoder still references would need a GPU-to-GPU frame copy, which
           the VAAPI hwcontext does not provide. */
        av_frame_unref(hw_frm_.get());
        if (av_hwframe_get_buffer(hw_frames_.get(), hw_frm_.get(), 0) < 0 ||
            av_hwframe_transfer_data(hw_frm_.get(), sw_frm_.get(), 0) < 0)
            throw EncodingError("failed to upload image to the hardware encoder");
        encoder_input = hw_frm_.get();
    }
#endif
    /* The presentation time stamp advances by the gap since the previous image
       rather than by the distance from the first one. Deriving it from a fixed
       origin breaks as soon as the ROS clock jumps backwards, which is exactly
       what a looping bag or a simulation reset does: every following frame ends
       up clamped to one tick after its predecessor, and the encoder concludes
       the stream runs at 300 fps. */
    std::int64_t pts;
    if (last_pts_ < 0)
    {
        pts = 0;
    }
    else
    {
        const double gap = (stamp - last_ts_).seconds();
        /* A gap that is negative, or long enough to be a discontinuity rather
           than a dropped frame, falls back to one nominal frame interval. */
        const double nominal = ctx_->framerate.num > 0
                                   ? static_cast<double>(ctx_->framerate.den) / ctx_->framerate.num
                                   : 1.0 / 30.0;
        const double step = (gap <= 0.0 || gap > MAX_FRAME_GAP_SECONDS) ? nominal : gap;
        pts = last_pts_ + std::max<std::int64_t>(1, static_cast<std::int64_t>(std::llround(300 * step)));
    }
    encoder_input->pts = pts;
    last_pts_ = pts;
    last_ts_ = stamp;
    if ((result = avcodec_send_frame(ctx_.get(), encoder_input)) != 0)
    {
        char errbuf[80];
        throw EncodingError(std::format("failed to send video frame to encoder: {}",
                                        av_make_error_string(errbuf, sizeof(errbuf), result)));
    }
    pending_inputs_.emplace(pts, InputMetadata{stamp, image.header.frame_id});
    std::size_t count = 0;
    while ((result = avcodec_receive_packet(ctx_.get(), pkt_.get())) == 0)
    {
        auto input = pending_inputs_.find(pkt_->pts);
        if (input == pending_inputs_.end() && pkt_->pts == AV_NOPTS_VALUE)
            input = pending_inputs_.begin(); // no B-frames; oldest pending picture
        if (input == pending_inputs_.end())
        {
            av_packet_unref(pkt_.get());
            throw EncodingError("encoder returned a packet without matching input metadata");
        }
        EncodedAccessUnit unit{{}, input->second.stamp, std::move(input->second.frame_id)};
        pending_inputs_.erase(input);
        if (codec_ == VideoCodec::H264 || codec_ == VideoCodec::H265)
            count += splitNALs(unit.nals, pkt_->data, pkt_->size, unit.stamp);
        else if (pkt_->size)
        {
            ++count;
            unit.nals.push_back(std::make_shared<FrameData>(pkt_->data, pkt_->size, unit.stamp));
        }
        if (!unit.nals.empty())
            access_units_.push_back(std::move(unit));
    }
    if (pending_inputs_.size() > 1024)
        throw EncodingError("encoder is not returning buffered pictures");
    av_packet_unref(pkt_.get());
    if (result != AVERROR(EAGAIN))
    {
        char errbuf[80];
        throw EncodingError(std::format("failed to receive packets from encoder: {}",
                                        av_make_error_string(errbuf, sizeof(errbuf), result)));
    }
    return count;
}

std::optional<StreamEncoder::EncodedAccessUnit> StreamEncoder::nextAccessUnit() noexcept
{
    if (access_units_.empty()) return {};
    auto unit = std::move(access_units_.front());
    access_units_.pop_front();
    return unit;
}

FrameDataPtr StreamEncoder::nextPacket() noexcept
{
    if (access_units_.empty()) return {};
    auto& nals = access_units_.front().nals;
    auto packet = std::move(nals.front());
    nals.erase(nals.begin());
    if (nals.empty()) access_units_.pop_front();
    return packet;
}

VideoCodec StreamEncoder::codec() const noexcept
{
    return codec_;
}

bool StreamEncoder::hwAccel() const noexcept
{
    // Matches the hardware entries excluded by use_hw_encoder in the candidate table.
    return ctx_ && ctx_->codec && std::strchr(ctx_->codec->name, '_') != nullptr;
}

AVCodecContext* StreamEncoder::context() noexcept
{
    return ctx_.get();
}

std::int64_t StreamEncoder::lastPresentationTimestamp() const noexcept
{
    return last_pts_;
}

}  // namespace rtsp_image_transport
