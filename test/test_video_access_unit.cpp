// SPDX-License-Identifier: Apache-2.0
#include "compressed_video_publisher.h"
#include "stream_decoder.h"
#include "stream_encoder.h"
#include "test_helpers.h"
#include "video_access_unit.h"

#include <gtest/gtest.h>

#include <condition_variable>
#include <mutex>

using namespace rtsp_image_transport;
using namespace rtsp_image_transport::test;
using namespace std::chrono_literals;

namespace
{
bool parameterSet(VideoCodec codec, const FrameDataPtr& nal)
{
    if (!nal->length())
        return false;
    const unsigned type = codec == VideoCodec::H264 ? nal->data()[0] & 31u : (nal->data()[0] >> 1) & 63u;
    return codec == VideoCodec::H264 ? type == 7 || type == 8 : type >= 32 && type <= 34;
}

std::vector<uint8_t> annexB(VideoCodec codec, const StreamEncoder::EncodedAccessUnit& unit, bool parameters = true,
                            bool pictures = true)
{
    std::vector<uint8_t> bytes;
    for (const auto& nal : unit.nals)
    {
        bool is_parameter = parameterSet(codec, nal);
        if (is_parameter ? !parameters : !pictures)
            continue;
        bytes.insert(bytes.end(), {0, 0, 0, 1});
        bytes.insert(bytes.end(), nal->data(), nal->data() + nal->length());
    }
    return bytes;
}

class VideoAccessUnitTest : public testing::TestWithParam<VideoCodec>
{
  protected:
    void SetUp() override
    {
        try
        {
            encoder = std::make_unique<StreamEncoder>(GetParam(), false);
        }
        catch (const std::exception& e)
        {
            GTEST_SKIP() << e.what();
        }
        encoder->setFramerate(30);
        encoder->setKeyframeInterval(4);
        encoder->setPackageSizeHint(400);
        for (unsigned n = 0; n < 16; ++n)
        {
            auto image = makeTestImage(160, 120, n);
            image.header.frame_id = "camera_optical";
            encoder->encodeVideo(image);
            while (auto unit = encoder->nextAccessUnit())
                units.push_back(std::move(*unit));
        }
        ASSERT_GE(units.size(), 8u);
    }

    std::unique_ptr<StreamEncoder> encoder;
    std::vector<StreamEncoder::EncodedAccessUnit> units;
};
} // namespace

TEST_P(VideoAccessUnitTest, RepeatsParameterSetsAndPreservesPacketMetadata)
{
    auto codec = GetParam();
    VideoAccessUnit normalizer;
    std::size_t keys = 0;
    for (std::size_t n = 0; n < units.size(); ++n)
    {
        const auto& unit = units[n];
        EXPECT_EQ(unit.stamp.nanoseconds(), BASE_STAMP_NS + static_cast<std::int64_t>(n) * FRAME_INTERVAL_NS);
        EXPECT_EQ(unit.frame_id, "camera_optical");
        auto original = annexB(codec, unit);
        const bool key = isRandomAccessUnit(codec, original);
        auto packet = normalizer.prepare(codec, keys ? annexB(codec, unit, false) : original);
        ASSERT_TRUE(packet) << "packet " << n;
        if (key)
        {
            ++keys;
            // Decode the keyframe independently, with no previously opened
            // session or cached codec configuration.
            StreamDecoder::Options options;
            options.use_hw_decoder = false;
            StreamDecoder decoder(codec, options);
            decoder.decodeVideo(std::make_shared<FrameData>(packet->data(), packet->size(), unit.stamp));
            auto image = decoder.nextFrame();
            ASSERT_TRUE(image) << "keyframe " << n << " is not independently decodable";
            EXPECT_EQ(image->width, 160u);
            EXPECT_EQ(rclcpp::Time(image->header.stamp).nanoseconds(), unit.stamp.nanoseconds());
        }
    }
    EXPECT_GE(keys, 2u);
    EXPECT_FALSE(normalizer.sawBFrame());
}

TEST_P(VideoAccessUnitTest, StartsAtKeyframeAndResetsAtDiscontinuity)
{
    auto codec = GetParam();
    VideoAccessUnit normalizer;
    auto first = annexB(codec, units.front());
    ASSERT_TRUE(isRandomAccessUnit(codec, first));
    auto setup = annexB(codec, units.front(), true, false);
    ASSERT_FALSE(setup.empty());
    EXPECT_FALSE(normalizer.prepare(codec, setup));
    auto delta = annexB(codec, units[1], false);
    ASSERT_FALSE(isRandomAccessUnit(codec, delta));
    EXPECT_FALSE(normalizer.prepare(codec, delta));
    EXPECT_TRUE(normalizer.prepare(codec, annexB(codec, units.front(), false)));
    EXPECT_TRUE(normalizer.prepare(codec, delta));
    normalizer.discontinuity();
    EXPECT_FALSE(normalizer.prepare(codec, delta));
    EXPECT_TRUE(normalizer.prepare(codec, annexB(codec, units.front(), false)));
    normalizer.reset();
    EXPECT_FALSE(normalizer.prepare(codec, annexB(codec, units.front(), false)));
}

TEST_P(VideoAccessUnitTest, SlowPublisherCannotGrowQueueOrEmitDeltaAfterOverflow)
{
    using Message = CompressedVideoPublisher::Message;
    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false, release = false;
    std::vector<Message> delivered;
    CompressedVideoPublisher publisher(
        [&](Message&& msg)
        {
            std::unique_lock lock{mutex};
            entered = true;
            cv.notify_all();
            cv.wait_for(lock, 5s, [&] { return release; });
            delivered.push_back(std::move(msg));
            cv.notify_all();
        },
        [] { return true; }, rclcpp::get_logger("test_video_queue"), 1, 1u << 20);

    auto enqueue = [&](std::size_t n)
    {
        const auto& unit = units[n];
        publisher.enqueueNals(GetParam(), unit.nals, unit.stamp, unit.frame_id);
    };
    enqueue(0);
    {
        std::unique_lock lock{mutex};
        ASSERT_TRUE(cv.wait_for(lock, 5s, [&] { return entered; }));
    }
    enqueue(1); // fills pending queue while first keyframe is publishing
    enqueue(2); // overflow
    enqueue(3); // dependent picture must be discarded
    auto key = std::find_if(units.begin() + 4, units.end(),
                            [&](const auto& unit) { return isRandomAccessUnit(GetParam(), annexB(GetParam(), unit)); });
    ASSERT_NE(key, units.end());
    enqueue(std::distance(units.begin(), key));
    {
        std::unique_lock lock{mutex};
        release = true;
        cv.notify_all();
        ASSERT_TRUE(cv.wait_for(lock, 5s, [&] { return delivered.size() >= 2; }));
        ASSERT_EQ(delivered.size(), 2u);
        EXPECT_TRUE(isRandomAccessUnit(GetParam(), delivered.back().data));
        EXPECT_EQ(delivered.back().header.frame_id, "camera_optical");
    }
    EXPECT_GE(publisher.dropped(), 2u);
}

TEST_P(VideoAccessUnitTest, DiscardedPictureAndNewSourceRequireRandomAccess)
{
    using Message = CompressedVideoPublisher::Message;
    const auto codec = GetParam();
    std::vector<Message> delivered;
    {
        CompressedVideoPublisher publisher([&](Message&& msg) { delivered.push_back(std::move(msg)); },
                                           [] { return true; }, rclcpp::get_logger("test_video_discontinuity"));
        auto enqueue = [&](unsigned n, bool parameters, unsigned ssrc, bool discontinuity = false)
        {
            auto bytes = annexB(codec, units[n], parameters);
            auto frame = std::make_shared<FrameData>(bytes.data(), bytes.size(), units[n].stamp);
            frame->rtp_ssrc = ssrc;
            frame->discontinuity = discontinuity;
            publisher.enqueue(codec, frame, units[n].stamp, units[n].frame_id);
        };
        enqueue(0, true, 1);        // initial keyframe
        enqueue(1, false, 1, true); // loss, suppress dependent pictures
        enqueue(1, false, 1); // another dependent picture
        enqueue(0, false, 1); // keyframe with configuration from source 1
        enqueue(0, false, 2); // new SSRC must not reuse source 1's configuration
        enqueue(0, true, 2);  // fresh configuration
    }
    ASSERT_EQ(delivered.size(), 3u);
    for (const auto& msg : delivered)
        EXPECT_TRUE(isRandomAccessUnit(codec, msg.data));
}

TEST(VideoAccessUnit, VideoTopicFollowsResolvedTransportName)
{
    EXPECT_EQ(videoTopicForUrl("/camera/image/rtsp"), "/camera/image/rtsp_video");
    EXPECT_EQ(videoTopicForUrl("/camera/image/rtsp_url"), "/camera/image/rtsp_video");
}

TEST(VideoAccessUnit, RejectsBPicture)
{
    VideoAccessUnit normalizer;
    // H.264 non-IDR slice with first_mb_in_slice=0 and slice_type=1 (B).
    const std::vector<uint8_t> b{0, 0, 1, 0x41, 0xa0};
    EXPECT_FALSE(normalizer.prepare(VideoCodec::H264, b));
    EXPECT_TRUE(normalizer.sawBFrame());
}

INSTANTIATE_TEST_SUITE_P(H26x, VideoAccessUnitTest, testing::Values(VideoCodec::H264, VideoCodec::H265));
