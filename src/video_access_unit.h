// SPDX-License-Identifier: Apache-2.0
#ifndef RTSP_IMAGE_TRANSPORT_VIDEO_ACCESS_UNIT_H_
#define RTSP_IMAGE_TRANSPORT_VIDEO_ACCESS_UNIT_H_

#include "video_codec.h"

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <vector>

namespace rtsp_image_transport
{

// The strings understood by video-aware CompressedImage consumers.
const char* compressedVideoFormat(VideoCodec codec) noexcept;
VideoCodec compressedVideoCodec(const std::string& format) noexcept;
bool isRandomAccessUnit(VideoCodec codec, std::span<const uint8_t> annex_b) noexcept;

// Normalize H.264/H.265 Annex B access units for independently decodable
// recording segments. Parameter-only input updates the cache, but is never
// emitted as an image. Cache entries are scoped to one encoder/RTSP session.
class VideoAccessUnit
{
  public:
    static constexpr std::size_t MAX_BYTES = 16u << 20;
    void reset();
    void discontinuity() noexcept { waiting_ = true; }
    std::optional<std::vector<uint8_t>> prepare(VideoCodec codec, std::span<const uint8_t> data);
    bool sawBFrame() const noexcept { return saw_b_frame_; }

  private:
    // Parameter sets indexed by type and bitstream identifier.
    std::array<std::map<unsigned, std::vector<uint8_t>>, 3> sets_;
    std::size_t parameter_bytes_ = 0;
    VideoCodec codec_ = VideoCodec::Unknown;
    bool waiting_ = true;
    bool saw_b_frame_ = false;
};

} // namespace rtsp_image_transport

#endif
