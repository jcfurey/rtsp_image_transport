// SPDX-License-Identifier: Apache-2.0
#include "private_rtsp_auth.h"

#include <gtest/gtest.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sys/stat.h>
#include <unistd.h>

using namespace rtsp_image_transport;

TEST(PrivateRtspAuth, EndpointScoping)
{
    EXPECT_TRUE(matchesPrivateRtspUrl("rtsp://camera.example/stream", "rtsp://camera.example/stream", ""));
    EXPECT_FALSE(matchesPrivateRtspUrl("rtsp://other.example/stream", "rtsp://camera.example/stream", ""));
    EXPECT_TRUE(matchesPrivateRtspUrl("rtsp://camera.example/camera9", "", "rtsp://camera.example/camera"));
    EXPECT_FALSE(matchesPrivateRtspUrl("rtsp://camera.example/camera9", "", "rtsp://camera.example/camera", '5'));
    EXPECT_FALSE(matchesPrivateRtspUrl("rtsp://camera.example/camera0/extra", "", "rtsp://camera.example/camera"));
    EXPECT_FALSE(matchesPrivateRtspUrl("rtsp://camera.example/camera0?other", "", "rtsp://camera.example/camera"));
    EXPECT_FALSE(matchesPrivateRtspUrl("rtsp://other.example/camera0", "", "rtsp://camera.example/camera"));
    EXPECT_FALSE(matchesPrivateRtspUrl("rtsp://camera.example/camera0", "", ""));
}

class PrivateRtspAuthFile : public testing::Test
{
protected:
    void SetUp() override
    {
        char pattern[] = "/tmp/rtsp-auth-test-XXXXXX";
        const char* path = mkdtemp(pattern);
        ASSERT_NE(path, nullptr);
        directory = path;
        file = directory / "credentials";
    }
    void TearDown() override
    {
        if (!directory.empty())
            std::filesystem::remove_all(directory);
    }
    void write(std::string_view contents)
    {
        std::ofstream out(file, std::ios::binary);
        out.write(contents.data(), contents.size());
        out.close();
        ASSERT_EQ(chmod(file.c_str(), 0600), 0);
    }
    std::filesystem::path directory, file;
};

TEST_F(PrivateRtspAuthFile, ReadsExactlyTwoPrivateLines)
{
    write("test-user\ntest-password\n");
    auto auth = readPrivateRtspCredentials(file.c_str());
    ASSERT_TRUE(auth);
    EXPECT_EQ(auth->username, "test-user");
    EXPECT_EQ(auth->password, "test-password");
    write("test-user\r\ntest-password\r\n");
    EXPECT_TRUE(readPrivateRtspCredentials(file.c_str()));
}

TEST_F(PrivateRtspAuthFile, RejectsPublicOrSpecialFiles)
{
    write("test-user\ntest-password\n");
    ASSERT_EQ(chmod(file.c_str(), 0644), 0);
    EXPECT_FALSE(readPrivateRtspCredentials(file.c_str()));
    ASSERT_EQ(chmod(file.c_str(), 0600), 0);
    auto link = directory / "link";
    std::filesystem::create_symlink(file, link);
    EXPECT_FALSE(readPrivateRtspCredentials(link.c_str()));
    EXPECT_FALSE(readPrivateRtspCredentials(directory.c_str()));
    auto fifo = directory / "fifo";
    ASSERT_EQ(mkfifo(fifo.c_str(), 0600), 0);
    EXPECT_FALSE(readPrivateRtspCredentials(fifo.c_str()));
}

TEST_F(PrivateRtspAuthFile, RejectsMalformedAndOversizedFiles)
{
    for (const auto& contents : {"", "username", "username\n", "\npassword",
                                  "username\npassword\nextra", "username\npassword\n\n"})
    {
        write(contents);
        EXPECT_FALSE(readPrivateRtspCredentials(file.c_str()));
    }
    write(std::string("user\0name\npassword", 18));
    EXPECT_FALSE(readPrivateRtspCredentials(file.c_str()));
    write(std::string(4097, 'x'));
    EXPECT_FALSE(readPrivateRtspCredentials(file.c_str()));
}
