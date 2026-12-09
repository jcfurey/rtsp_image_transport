****************************
RTSP Image Transport for ROS
****************************

Overview
========

This package allows ROS 2 nodes to publish and subscribe image topics using the
`Real Time Streaming Protocol (RTSP)`_. Unlike regular `image_transport`_
plugins, the ``rtsp_image_transport`` does not transmit image data in-band. The
publisher publishes a reliable, transient-local `std_msgs/String`_ message
with the URL of an :RFC:`2326` compliant RTSP server, which serves the video.
Subscribers listen for URLs on the ROS topic and automatically reconnect
to the corresponding location.

Use Cases
=========

``rtsp_image_transport`` is intended for streaming live videos to one or more
users. The RTSP server supports multicast transmission, so it will potentially
save a huge amount of bandwidth if many clients are viewing the same video
stream.

The ``rtsp_image_transport`` plugin is compatible with many commercially
available IP cameras. You can use the ``publish_rtsp_stream`` node to create an
image topic with RTSP transport that reuses the existing RTSP stream.

Building
========

The package uses `ament_cmake_auto`_, so the dependencies are declared once in
``package.xml``. Besides those it needs `live555_vendor`_ and the FFmpeg
development libraries::

  sudo apt install libavcodec-dev libavformat-dev libavutil-dev libswscale-dev
  colcon build --packages-select rtsp_image_transport

Source the resulting overlay before using the launch files or plugins.
The core transport has no OpenCV or camera-driver dependency.

ROS Image Topic to RTSP
=======================

The package includes launch files for encoding a regular
``sensor_msgs/Image`` topic and serving it to native RTSP clients. H.264 is the broadly compatible choice::

  ros2 launch rtsp_image_transport ros_to_rtsp_h264.launch.yaml \
      input_topic:=/camera/image_raw \
      output_topic:=/camera/image_h264/rtsp

The HEVC example uses less bandwidth at comparable quality::

  ros2 launch rtsp_image_transport ros_to_rtsp_h265.launch.yaml \
      input_topic:=/camera/image_raw \
      output_topic:=/camera/image_h265/rtsp

Those topic arguments are normally the only values to change. The H.264 and
H.265 examples default to ports 8555 and 8556, respectively, and also accept
``rtsp_port``, ``bitrate`` and ``framerate`` launch arguments.

The launch files also accept ``keyframe_interval`` and ``intra_refresh`` for
tuning startup and recovery on lossy links. See the
`encoder tuning guide <docs/transport_tuning.rst#encoder-tuning>`_ for
trade-offs and late-join considerations.

Both examples request a hardware encoder and transparently fall back to
software when the machine has no usable one. On NVIDIA hardware the selected
encoder is logged as ``h264_nvenc`` or ``hevc_nvenc``.

Malformed images are dropped with a diagnostic, and the next valid image can
still be encoded. Dimensions, row stride, and buffer length are checked before
pixel conversion. NV12, NV21, and NV24 inputs include their chroma planes;
``step`` is the luma row stride, with twice that stride for NV24 chroma.
A resolution change restarts the encoder. Other encoder errors are retried
with a one-second cooldown; a hardware encoder that fails on the actual stream
falls back to software until parameters are updated.

The output ROS topic carries the URL, not the video. Read it once, then hand
the value to ffplay, VLC, GStreamer, or another RTSP client::

  ros2 topic echo --once /camera/image_h264/rtsp
  ros2 run rtsp_image_transport play_rtsp rtsp://HOST:8555/ -rtsp_transport tcp

``play_rtsp`` is an installed ffplay helper with the tested playback settings:
single-threaded low-delay decoding, video clock sync, reduced buffering, and
an SDL vsync override. Its default UDP profile targets local viewing; supply
additional ffplay options after the URL to override those defaults.

The examples request best-effort input QoS with depth 1. That accepts both the
usual ``SensorDataQoS`` camera publisher and a reliable publisher, while
preventing old images from queuing ahead of the encoder. The encoder itself is
configured for no B-frames, zero look-ahead and the hardware encoder's
low-latency preset.

The relay is demand-driven. H.264/H.265 publishers first encode an initial
image to retain decoder setup data for SDP. This lets Android and other
clients accept the first DESCRIBE without another viewer starting video first.
Setup data survives client disconnects and is cleared on session restart.
After that initial setup, while no native client is playing the stream,
``image_transport republish`` releases its raw input subscription and the
encoder does no work. A native RTSP PLAY request activates the subscription;
disconnecting the last client releases it again. Merely reading the URL does
not leave a high-bandwidth raw subscription or GPU encoder running.

If starting the relay by hand instead of using the launch YAML, remap the full
``out/rtsp`` topic. In ROS 2, remapping ``out`` alone does not also remap that
child transport topic::

  ros2 run image_transport republish --ros-args \
      -p in_transport:=raw -p out_transport:=rtsp \
      -p out.rtsp.codec:=H264 -p out.rtsp.use_hw_encoder:=true \
      -r in:=/camera/image_raw \
      -r out/rtsp:=/camera/image_h264/rtsp

Native RTSP Playback
====================

The installed helper works with any compatible RTSP camera stream::

  ros2 run rtsp_image_transport play_rtsp rtsp://HOST:8555/PATH

The `general playback guide <docs/low_latency_playback.rst>`_ explains the
camera-independent viewer profile, UDP/TCP and buffering overrides, the ROS
decoder's existing hardware and queue-latency controls, and how to measure the
complete playback path. The helper changes settings only for its ffplay
process; camera capture configuration stays in the source's launch file.

Camera Capture Profiles
=======================

The package provides composed capture/encoding profiles for RealSense color
and Lucid GigE cameras, alongside the ZED example::

  ros2 launch rtsp_image_transport realsense_rtsp.launch.py
  ros2 launch rtsp_image_transport lucid_rtsp.launch.py serial_number:=YOUR_SERIAL

Run one capture command for the attached camera, then use ``play_rtsp`` in
another terminal. Vendor drivers and SDKs are optional. The `camera profile
guide <docs/camera_profiles.rst>`_ documents color-only RealSense settings,
optional native YUYV, native Lucid formats, GigE packet controls, parameter
overrides, existing camera applications, and the hardware-validation limits.

USB ZED Capture and Playback
============================

The package includes a standalone ZED 2 UVC example with native YUYV capture,
composed camera/encoder nodes, and an optional RTSP-to-ROS decoder. With the
optional ``v4l2_camera`` and ``v4l-utils`` dependencies installed::

  ros2 launch rtsp_image_transport zed_rtsp.launch.py \
      composed:=true output_encoding:=yuv422_yuy2 \
      framerate:=60 bitrate:=12000000

In another terminal::

  ros2 run rtsp_image_transport play_rtsp

The `ZED capture and playback guide <docs/zed_rtsp.rst>`_ documents all launch
options, playback overrides, optional dependencies, and the measurement
method. Repeated real-camera runs measured 62-67 ms from the V4L2 capture
timestamp to renderer completion at 2560x720 stereo and 60 fps; compositor and
physical display latency are additional.

NVENC now explicitly disables its asynchronous output delay. The
``zerolatency`` setting alone disables reordering but leaves ready encoded
frames queued until future frames arrive. A hardware regression test checks
that the first image produces output without those extra input frames.

RTSP to ROS Image Topic
=======================

The receiving counterpart, decoding a stream back onto a
``sensor_msgs/Image`` topic::

  ros2 launch rtsp_image_transport rtsp_to_ros.launch.yaml \
      input_topic:=/camera/image_h264/rtsp \
      output_topic:=/camera/image_decoded

It is configured for latency throughout: RTP over UDP with a 2 MiB receive
buffer, minimal decoder buffering, and best-effort depth-1 output QoS, since a
consumer that has fallen behind on live video wants the newest frame rather
than a replay of the one it missed. ``max_latency`` and ``rtp_over_tcp`` are
launch arguments; see the `transport tuning guide <docs/transport_tuning.rst>`_.

Use separate raw and decoded topics when both relays share a ROS graph.
The launch file also exposes ``frame_id``, ``timestamp_source``,
``use_sim_time``, ``low_latency``, ``timeout`` and the reconnect delays. For a
camera whose clock is not synchronized with ROS, use receive timestamps::

  ros2 launch rtsp_image_transport rtsp_to_ros.launch.yaml \
      input_topic:=/camera/image/rtsp output_topic:=/camera/image_decoded \
      frame_id:=camera_optical_frame timestamp_source:=1

To advertise an existing camera without re-encoding its stream::

  ros2 run rtsp_image_transport publish_rtsp_stream rtsp://camera.example/stream \
      --ros-args --remap image:=/camera/image

This publishes the URL at ``/camera/image/rtsp`` along with a 1x1 placeholder
on the raw image topic. Use the RTSP transport for actual images. The
``rtsp_camera_proxy`` executable can also relay external RTSP cameras through
a local RTSP server.

Private RTSP authentication
===========================

An RTSP URL may contain credentials, but publishing those credentials in a
ROS String makes them visible to other DDS participants and recorded bags.
For an authenticated external RTSP server, subscribers can instead read a
local, owner-only credential file. The file contains exactly two nonempty
lines (username, password), must be a regular file owned by the receiving
process's effective user, and must not grant group or other permissions.
Set its mode to 0600. The path and the endpoint scope are environment
variables, not ROS parameters::

  export RTSP_IMAGE_TRANSPORT_AUTH_FILE="$HOME/.config/rtsp/credentials"
  export RTSP_IMAGE_TRANSPORT_AUTH_URL="rtsp://camera.example/stream"

For a group of cameras sharing credentials, set
``RTSP_IMAGE_TRANSPORT_AUTH_BASE`` instead (or in addition), to an exact URL
prefix immediately followed by one decimal digit, 0 through 9::

  export RTSP_IMAGE_TRANSPORT_AUTH_BASE="rtsp://camera.example:8555/camera"

Only the exact configured URL or a single-digit endpoint under this literal
base is eligible; arbitrary hosts and additional path/query suffixes are
not matched. If no matching configuration is present, ordinary RTSP
authentication behavior is unchanged. The old
``NEOUSYS_RTSP_AUTH_FILE`` / ``NEOUSYS_RTSP_AUTH_BASE`` names remain supported
when the new file variable is unset, limited to digits 0–5.

Keep the credential file outside source control and use only trusted
RTSP servers and network paths. RTSP authentication does not encrypt the
video stream.

Transport Configuration
=======================

The defaults target live video: hardware encode/decode when available, UDP
RTP, bounded queues, and reconnect after failures or stream termination.
The `transport configuration and tuning guide <docs/transport_tuning.rst>`_
describes the settings and trade-offs:

* `Publisher parameters <docs/transport_tuning.rst#publisher-parameters>`_
* `Hardware accelerated decoding <docs/transport_tuning.rst#hardware-accelerated-decoding>`_
* `Latency and queue limits <docs/transport_tuning.rst#latency>`_
* `RTP transport and packet loss <docs/transport_tuning.rst#rtp-transport-and-packet-loss>`_
* `Video subsession selection <docs/transport_tuning.rst#multiple-video-subsessions>`_
* `Connection recovery <docs/transport_tuning.rst#connection-recovery>`_
* `Quality of service <docs/transport_tuning.rst#quality-of-service>`_
* `ROS time and simulated time <docs/transport_tuning.rst#ros-time-and-simulated-time>`_

Recording and Playback
======================

The optional ``rtsp_video`` companion topic carries compressed H.264/H.265
pictures in a standard ``sensor_msgs/CompressedImage`` message. It is
recordable with rosbag2, playable in compatible viewers, and decodable
through the ``rtsp_video`` image_transport subscriber without an RTSP server.
No extra encode or decode is required to publish the recorded bitstream::

  ros2 launch rtsp_image_transport ros_to_rtsp_h264.launch.yaml \
      publish_compressed_video:=true
  ros2 bag record -s mcap --topics /camera/image_h264/rtsp_video

For an external IP camera, use ``rtsp_to_video.launch.yaml`` with its URL
topic. See the `video recording and replay guide <docs/video_recording.rst>`_
for naming, timestamps, keyframes, and ROS playback.

Recording only ``<base topic>/rtsp`` still captures the URL rather than video.
For uncompressed recordings, decode to a raw image topic first::

  ros2 run image_transport republish --ros-args \
      -p in_transport:=rtsp -p out_transport:=raw \
      -r in/rtsp:=/camera/image/rtsp -r out:=/camera/image/raw
  ros2 bag record /camera/image/raw

If replaying a recorded URL topic rather than video, set
``-p in.rtsp.reconnect_policy:=0`` to avoid repeated connection attempts to
an unavailable stream.

Supported image_transport versions
==================================

The transport supports both the legacy plugin API used by Jazzy and Kilted and
the node-interface API introduced in ``image_transport`` 6.4.

On 6.4+ the subscriber uses an independent ROS clock managed by
``rclcpp::TimeSource``, so ``use_sim_time`` and runtime clock changes work
without the node clock interface. Automatic timestamp selection follows
``/clock`` while simulated time is enabled. Frame notifications and retries
use the node's ROS context, including explicitly created contexts.
The plugin manifest declares the transport name and the URL message type
(``std_msgs/msg/String``) for image_transport's metadata discovery.

Tests
=====

The package ships a GoogleTest suite covering codec selection, the decoder
(every supported codec, hardware selection and fallback, time stamps, frame
dropping), the encoder, an encode/decode round trip, the Live555 event loop,
the graph monitor, and a loopback integration test that serves a real RTSP
session on localhost and decodes what comes back. Robustness tests exercise
both UDP and TCP, malformed image recovery, resolution and URL changes,
camera startup after an initial failure, concurrent clients, and destruction
while the executor keeps running::

  colcon build --packages-select rtsp_image_transport --cmake-args -DBUILD_TESTING=ON
  colcon test --packages-select rtsp_image_transport
  colcon test-result --all

Tests skip themselves when the FFmpeg build lacks a needed encoder, and the
hardware decoding tests adapt to whatever the machine actually has, so the
suite can run on a headless build server and exercise GPU paths when available.

Optional `benchmark and diagnostic programs <benchmark/README.md>`_ cover
latency, throughput and packet-loss behaviour. They are not part of CI.

Limitations
===========

If the image source is not a continuous video stream with roughly constant
frame rate, you may experience problems such as session timeouts or degraded
image quality.

Lossy compression may introduce artifacts that affect image processing
algorithms even when they are not visible to the human eye. Use a transport
that preserves the original pixels when required.

The RTSP URL topic alone does not contain video. Record the optional encoded
video companion topic or decoded raw images with `rosbag2`_; see
`Recording and Playback`_.

Supported Formats
=================

``rtsp_image_transport`` uses the `Live555`_ library for its RTSP server and
client implementation and the `FFmpeg`_ library for video compression. Starting
with FFmpeg 4, some codecs are hardware acceleratable. The following table
summarizes the options, subject to availability in your FFmpeg version and
compatible hardware:

.. list-table:: Codec support
   :header-rows: 1

   * - Codec
     - Software
     - NVIDIA
     - QSV [2]_
     - VAAPI
     - OMX
   * - H.264
     - Yes
     - Yes
     - Yes
     - Yes
     - Encoding
   * - H.265
     - Yes
     - Yes
     - Yes
     - Yes
     - No
   * - MPEG-4
     - Yes
     - Decoding
     - No
     - Encoding
     - No
   * - MPEG-2 [1]_
     - Decoding
     - Decoding
     - Decoding
     - Decoding
     - No
   * - H.263 [1]_
     - Decoding
     - No
     - No
     - No
     - No
   * - VP8
     - Yes
     - Decoding
     - Decoding
     - Yes
     - No
   * - VP9
     - Yes
     - Decoding
     - Yes
     - Yes
     - No
   * - AV1
     - Yes
     - Decoding
     - Yes
     - Yes
     - No
   * - MJPEG [1]_
     - Decoding
     - Decoding
     - Decoding
     - Decoding
     - No

Hardware decoding is also available through V4L2 stateful decoders
(``*_v4l2m2m``) and Rockchip MPP (``*_rkmpp``) where your FFmpeg build provides
them, which covers most ARM SoCs. The subscriber selects among whatever is
actually present; see `Hardware Accelerated Decoding`_.

The RTSP payload names recognised by the subscriber are ``H264``, ``H265``,
``MP4V-ES``, ``MPV`` (MPEG-1/2 elementary stream, :RFC:`2250`), ``H263``,
``H263-1998``, ``H263-2000``, ``VP8``, ``VP9``, ``AV1`` and ``JPEG``.

.. [1] ``rtsp_image_transport`` cannot create Motion JPEG (MJPEG), MPEG-2 or
    H.263 streams, only receive them for backwards compatibility with older
    IP cameras. If you really want to have independently compressed JPEG
    frames for your video stream, you can use the
    `compressed_image_transport`_ with JPEG compression instead.

.. [2] You need to install the Ubuntu package ``libmfx-gen1.2`` for QSV support.

.. _Real Time Streaming Protocol (RTSP): https://en.wikipedia.org/wiki/Real_Time_Streaming_Protocol

.. _image_transport: https://index.ros.org/p/image_transport/

.. _compressed_image_transport: https://index.ros.org/p/compressed_image_transport/

.. _std_msgs/String: https://docs.ros.org/en/rolling/p/std_msgs/msg/String.html

.. _Live555: http://www.live555.com/liveMedia

.. _FFmpeg: https://ffmpeg.org/

.. _rosbag2: https://index.ros.org/p/rosbag2/

.. _ament_cmake_auto: https://index.ros.org/p/ament_cmake_auto/

.. _live555_vendor: https://github.com/fkie/live555_vendor
