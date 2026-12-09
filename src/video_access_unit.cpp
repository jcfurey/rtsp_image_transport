// SPDX-License-Identifier: Apache-2.0
#include "video_access_unit.h"

#include <algorithm>
#include <limits>

namespace rtsp_image_transport
{
namespace
{

constexpr uint8_t START_CODE[] = {0, 0, 0, 1};
constexpr std::size_t MAX_PARAMETER_SET = 65536;
constexpr std::size_t MAX_PARAMETER_BYTES = 1u << 20;

struct Nal
{
    std::span<const uint8_t> data;
    unsigned type;
};

// A start code may be three or four bytes. Strip trailing zero bytes between
// NALs; emulation prevention makes an embedded start code impossible.
template <class Callback> void forEachNal(VideoCodec codec, std::span<const uint8_t> data, Callback callback)
{
    std::size_t start = data.size();
    for (std::size_t i = 0; i + 2 < data.size(); ++i)
    {
        if (data[i] || data[i + 1] || data[i + 2] != 1)
            continue;
        if (start < i)
        {
            auto end = i;
            while (end > start && data[end - 1] == 0)
                --end;
            if (end > start && (codec == VideoCodec::H264 || end - start >= 2))
                callback(Nal{data.subspan(start, end - start),
                             codec == VideoCodec::H264 ? data[start] & 31u : (data[start] >> 1) & 63u});
        }
        start = i + 3;
        i += 2;
    }
    if (start < data.size() && (codec == VideoCodec::H264 || data.size() - start >= 2))
        callback(Nal{data.subspan(start), codec == VideoCodec::H264 ? data[start] & 31u : (data[start] >> 1) & 63u});
}

bool randomAccess(VideoCodec codec, unsigned type)
{
    return codec == VideoCodec::H264 ? type == 5 : type >= 16 && type <= 21;
}

// Read only the small header fields needed to identify parameter sets and
// slice types. Emulation-prevention bytes are removed while reading RBSP.
class Bits
{
  public:
    explicit Bits(std::span<const uint8_t> nal) : data_(nal) {}
    unsigned read(unsigned n)
    {
        unsigned value = 0;
        while (n-- && valid_)
        {
            if (!remaining_)
            {
                if (pos_ >= data_.size())
                {
                    valid_ = false;
                    break;
                }
                auto byte = data_[pos_++];
                if (zeros_ >= 2 && byte == 3)
                {
                    zeros_ = 0;
                    if (pos_ >= data_.size())
                    {
                        valid_ = false;
                        break;
                    }
                    byte = data_[pos_++];
                }
                zeros_ = byte == 0 ? zeros_ + 1 : 0;
                current_ = byte;
                remaining_ = 8;
            }
            value = (value << 1) | ((current_ >> --remaining_) & 1u);
        }
        return value;
    }
    void skip(unsigned n)
    {
        while (n && valid_)
        {
            const auto count = std::min(n, 32u);
            read(count);
            n -= count;
        }
    }
    unsigned ue()
    {
        unsigned zeros = 0;
        while (valid_ && !read(1))
        {
            if (++zeros >= 31)
            {
                valid_ = false;
                return 0;
            }
        }
        return valid_ ? ((1u << zeros) - 1u) + read(zeros) : 0;
    }
    bool valid() const { return valid_; }

  private:
    std::span<const uint8_t> data_;
    std::size_t pos_ = 0;
    unsigned remaining_ = 0, current_ = 0, zeros_ = 0;
    bool valid_ = true;
};

int parameterIndex(VideoCodec codec, unsigned type)
{
    if (codec == VideoCodec::H264)
        return type == 7 ? 1 : type == 8 ? 2 : -1;
    return type >= 32 && type <= 34 ? static_cast<int>(type - 32) : -1;
}

std::optional<unsigned> parameterId(VideoCodec codec, const Nal& nal)
{
    Bits bits(nal.data.subspan(codec == VideoCodec::H264 ? 1 : 2));
    unsigned id = 0;
    if (codec == VideoCodec::H264)
    {
        if (nal.type == 7)
            bits.skip(24); // profile, constraints, level
        id = bits.ue();
        if (id > (nal.type == 7 ? 31u : 255u))
            return {};
    }
    else if (nal.type == 32)
        id = bits.read(4);
    else if (nal.type == 33)
    {
        bits.skip(4);
        const unsigned layers = bits.read(3);
        if (layers > 6)
            return {};
        bits.skip(1);
        bits.skip(96); // general profile_tier_level
        bool profile[7]{}, level[7]{};
        for (unsigned i = 0; i < layers; ++i)
        {
            profile[i] = bits.read(1);
            level[i] = bits.read(1);
        }
        if (layers)
            bits.skip(2 * (8 - layers));
        for (unsigned i = 0; i < layers; ++i)
        {
            if (profile[i])
                bits.skip(88);
            if (level[i])
                bits.skip(8);
        }
        id = bits.ue();
        if (id > 15)
            return {};
    }
    else
    {
        id = bits.ue();
        if (id > 63)
            return {};
    }
    return bits.valid() ? std::optional{id} : std::nullopt;
}

// First-slice B-picture detection. The HEVC PPS declares the number of
// extra bits preceding slice_type. Missing or malformed headers are not proof
// of a B-picture; the normalizer still requires complete parameter sets.
bool bSlice(VideoCodec codec, const Nal& nal, const std::map<unsigned, std::vector<uint8_t>>& pps)
{
    Bits bits(nal.data.subspan(codec == VideoCodec::H264 ? 1 : 2));
    if (codec == VideoCodec::H264)
    {
        if (nal.type != 1 && nal.type != 5)
            return false;
        bits.ue(); // first_mb_in_slice
        const auto type = bits.ue();
        return bits.valid() && type <= 9 && type % 5 == 1;
    }
    if (!bits.read(1))
        return false; // first_slice_segment_in_pic_flag
    if (nal.type >= 16 && nal.type <= 23)
        bits.skip(1);
    const auto id = bits.ue();
    auto it = pps.find(id);
    if (!bits.valid() || it == pps.end())
        return false;
    Bits pps_bits(std::span<const uint8_t>(it->second).subspan(2));
    pps_bits.ue();
    pps_bits.ue();
    pps_bits.skip(2); // dependent_slice_segments_enabled, output_flag_present
    const auto extra = pps_bits.read(3);
    if (!pps_bits.valid())
        return false;
    bits.skip(extra);
    const auto type = bits.ue();
    return bits.valid() && type == 0;
}

bool isPicture(VideoCodec codec, unsigned type)
{
    return codec == VideoCodec::H264 ? type >= 1 && type <= 5 : type <= 31;
}

// For a keyframe to be self-contained its slices must reference parameter
// sets we actually have, not simply any available SPS/PPS of the same codec.
bool knownReferences(VideoCodec codec, const Nal& nal,
                     const std::array<std::map<unsigned, std::vector<uint8_t>>, 3>& sets, unsigned& first_slices)
{
    Bits bits(nal.data.subspan(codec == VideoCodec::H264 ? 1 : 2));
    if (codec == VideoCodec::H264)
    {
        if (nal.type != 1 && nal.type != 5)
            return false;
        first_slices += bits.ue() == 0;
        bits.ue(); // slice_type
    }
    else
    {
        first_slices += bits.read(1);
        if (nal.type >= 16 && nal.type <= 23)
            bits.skip(1);
    }
    const unsigned pps = bits.ue();
    if (!bits.valid())
        return false;
    auto pps_it = sets[2].find(pps);
    if (pps_it == sets[2].end())
        return false;
    Bits pps_bits(std::span<const uint8_t>(pps_it->second).subspan(codec == VideoCodec::H264 ? 1 : 2));
    pps_bits.ue();
    const unsigned sps = pps_bits.ue();
    if (!pps_bits.valid())
        return false;
    auto sps_it = sets[1].find(sps);
    if (sps_it == sets[1].end())
        return false;
    if (codec == VideoCodec::H265)
    {
        Bits sps_bits(std::span<const uint8_t>(sps_it->second).subspan(2));
        const auto vps = sps_bits.read(4);
        return sps_bits.valid() && sets[0].contains(vps);
    }
    return true;
}

void appendNal(std::vector<uint8_t>& output, std::span<const uint8_t> nal)
{
    output.insert(output.end(), std::begin(START_CODE), std::end(START_CODE));
    output.insert(output.end(), nal.begin(), nal.end());
}
} // namespace

const char* compressedVideoFormat(VideoCodec codec) noexcept
{
    switch (codec)
    {
    case VideoCodec::H264:
        return "h264";
    case VideoCodec::H265:
        return "h265";
    default:
        return nullptr;
    }
}

VideoCodec compressedVideoCodec(const std::string& format) noexcept
{
    if (format == "h264")
        return VideoCodec::H264;
    if (format == "h265")
        return VideoCodec::H265;
    return VideoCodec::Unknown;
}

bool isRandomAccessUnit(VideoCodec codec, std::span<const uint8_t> data) noexcept
{
    if (!compressedVideoFormat(codec))
        return false;
    bool key = false;
    forEachNal(codec, data, [&](const Nal& nal) { key |= randomAccess(codec, nal.type); });
    return key;
}

void VideoAccessUnit::reset()
{
    for (auto& sets : sets_)
        sets.clear();
    parameter_bytes_ = 0;
    codec_ = VideoCodec::Unknown;
    waiting_ = true;
    saw_b_frame_ = false;
}

std::optional<std::vector<uint8_t>> VideoAccessUnit::prepare(VideoCodec codec, std::span<const uint8_t> data)
{
    if (codec != codec_)
    {
        reset();
        codec_ = codec;
    }
    if (!compressedVideoFormat(codec) || data.empty() || data.size() > MAX_BYTES)
    {
        discontinuity();
        return {};
    }

    bool picture = false, key = false, b_frame = false, cache_overflow = false;
    bool config_changed = false;
    // Cache all setup data first, so classification also works for cameras
    // that put parameter sets later in the same access unit.
    forEachNal(codec, data,
               [&](const Nal& nal)
               {
                   const int index = parameterIndex(codec, nal.type);
                   if (index < 0 || cache_overflow)
                       return;
                   if (nal.data.size() > MAX_PARAMETER_SET)
                   {
                       cache_overflow = true;
                       return;
                   }
                   if (auto id = parameterId(codec, nal))
                   {
                       auto& entry = sets_[index][*id];
                       if (!std::ranges::equal(entry, nal.data))
                       {
                           const auto remaining = parameter_bytes_ - entry.size();
                           if (nal.data.size() > MAX_PARAMETER_BYTES - remaining)
                           {
                               cache_overflow = true;
                               return;
                           }
                           config_changed = true;
                           entry.assign(nal.data.begin(), nal.data.end());
                           parameter_bytes_ = remaining + entry.size();
                       }
                   }
               });
    if (cache_overflow)
    {
        reset();
        return {};
    }
    unsigned first_slices = 0;
    bool known_references = true;
    forEachNal(codec, data,
               [&](const Nal& nal)
               {
                   if (isPicture(codec, nal.type))
                   {
                       picture = true;
                       key |= randomAccess(codec, nal.type);
                       b_frame |= bSlice(codec, nal, sets_[2]);
                       known_references &= knownReferences(codec, nal, sets_, first_slices);
                   }
               });
    if (b_frame)
    {
        saw_b_frame_ = true;
        discontinuity();
        return {};
    }
    if (config_changed && !key)
        discontinuity();
    if (!picture || (waiting_ && !key))
        return {};
    // An access unit missing its first slice or containing multiple pictures
    // is not a safe recording boundary. Loss of other slices may be invisible.
    if (!known_references || first_slices != 1)
    {
        discontinuity();
        return {};
    }

    std::vector<uint8_t> output;
    output.reserve(data.size());
    if (key)
    {
        // Put AUD first when present, then the latest parameter set for each
        // identifier, followed by the picture. Avoid duplicate setup NALs.
        const unsigned aud_type = codec == VideoCodec::H264 ? 9 : 35;
        forEachNal(codec, data,
                   [&](const Nal& nal)
                   {
                       if (nal.type == aud_type)
                           appendNal(output, nal.data);
                   });
        for (const auto& sets : sets_)
            for (const auto& [id, bytes] : sets)
                appendNal(output, bytes);
        forEachNal(codec, data,
                   [&](const Nal& nal)
                   {
                       if (nal.type != aud_type && parameterIndex(codec, nal.type) < 0)
                           appendNal(output, nal.data);
                   });
    }
    else
        output.assign(data.begin(), data.end());
    if (output.size() > MAX_BYTES)
    {
        discontinuity();
        return {};
    }
    waiting_ = false;
    return output;
}

} // namespace rtsp_image_transport
