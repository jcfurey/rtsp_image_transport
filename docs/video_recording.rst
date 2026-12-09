Compressed video recording and replay
=====================================

RTSP is an out-of-band transport: the ROS URL message is not the video
itself. To retain the coded pictures in ordinary rosbag2 recordings, offer
a separate, optional video topic. No decoder or second encoder is required
to produce the recording.

.. list-table:: Image transport topic conventions
   :header-rows: 1

   * - Topic (example base: ``/camera/image``)
     - Type
     - Purpose
   * - ``/camera/image/rtsp``
     - ``std_msgs/msg/String``
     - Reliable, transient-local RTSP URL (unchanged).
   * - ``/camera/image/rtsp_video``
     - ``sensor_msgs/msg/CompressedImage``
     - H.264/H.265 video access units, volatile.
   * - ``/camera/image/timing``
     - ``std_msgs/msg/String``
     - Receiver timing observations.

The standard ROS header carries the frame timestamp and frame ID.
The ``format`` field is exactly ``h264`` or ``h265``, and ``data`` carries
Annex B coded video. Each message contains one picture and may include
codec configuration. The existing ``compressed`` transport is not used:
it expects independently compressed still images.

Local ROS camera
----------------

Enable source-side recording, using the same encoder that serves live RTSP::

  ros2 launch rtsp_image_transport ros_to_rtsp_h264.launch.yaml \
      input_topic:=/camera/image_raw output_topic:=/camera/image/rtsp \
      publish_compressed_video:=true

The H.265 launch and optional camera capture profiles accept the same
argument. A subscriber to the video topic is sufficient to start the
encoder, even with no RTSP viewer. While no viewer or recorder needs video,
encoding stops after any initial SDP setup. Source image stamps and frame
IDs are preserved; the RTP timeline mapped to wall time is not used for
bag timestamps.

For a direct image_transport publisher, set
``<base>.rtsp.publish_compressed_video:=true``. The startup-only
``compressed_video_topic`` parameter overrides the derived topic name;
``compressed_video_reliable`` (default true) selects reliable or best-effort
DDS publication. These parameters are also exposed by the generic relay
launch files.

The upstream URL name remains ``<base>/rtsp``. To use an explicit URL name,
remap it to ``<base>/rtsp_url``; the companion still defaults to
``<base>/rtsp_video``. This is a name remap, not a second publisher.

External RTSP camera
--------------------

Advertise the camera URL, then bridge the compressed access units without
creating a decoder::

  ros2 run rtsp_image_transport publish_rtsp_stream rtsp://camera.example/stream \
      --ros-args -r image:=/camera/image
  ros2 launch rtsp_image_transport rtsp_to_video.launch.yaml \
      input_topic:=/camera/image/rtsp output_topic:=/camera/image/rtsp_video \
      frame_id:=camera_optical_frame timestamp_source:=1

The ``rtsp_to_video`` node is also available as the
``rtsp_image_transport::RtspToVideo`` component. It connects when a video or
timing subscriber needs it; ``keep_connected:=true`` maintains the connection
even when no readers are present. It uses reliable interleaved TCP by default
for this recording path; choose ``rtp_over_tcp:=false`` for UDP. RTSP
authentication, subsession selection, handshake/media timeout, and retry
parameters use the same semantics as the RTSP subscriber.

For applications already decoding a camera via ``rtsp_to_ros.launch.yaml``,
set ``publish_compressed_video:=true`` on that relay instead. It publishes
video from the same RTSP connection, before decoder queue dropping. The
standalone bridge remains appropriate if only recording is needed.
An image_transport republisher is lazy with respect to its *raw output*,
so the subscriber mirror alone does not start a dormant decoded-image relay.
Avoid running two publishers on the same video topic; when recording both
source and received video, explicitly choose distinct output topics.

Receive stamps use the same ``timestamp_source`` values as the RTSP
subscriber: sender media time (0), receiver ROS time (1), or automatic (2).
Sender presentation time is not necessarily camera exposure time. For a
remote camera, retain the timing topic if clock alignment matters.

Record and replay
-----------------

Record the video topic rather than the URL::

  ros2 bag record -s mcap --topics /camera/image/rtsp_video

Add camera calibration, transforms, timing and other application topics as
needed. Encoded bytes dominate the recording size (8 Mbit/s is about
3.6 GB per camera-hour, before bag overhead).

Video-aware viewers, including current Foxglove releases, can play
``sensor_msgs/msg/CompressedImage`` directly when the format is H.264/H.265.
For offline ROS processing, use the ``rtsp_video`` subscriber transport
with the usual image_transport republisher::

  ros2 launch rtsp_image_transport video_to_ros.launch.yaml \
      input_topic:=/camera/image/rtsp_video output_topic:=/camera/image_decoded
  ros2 bag play /path/to/bag

Or run the standard republisher manually::

  ros2 run image_transport republish --ros-args \
      -p in_transport:=rtsp_video -p out_transport:=raw \
      -r in/rtsp_video:=/camera/image/rtsp_video -r out:=/camera/image_decoded

The ``rtsp_video`` subscriber uses the existing hardware decoder with
software fallback. Its parameters use the ``<base>.rtsp_video.`` prefix,
including ``use_hw_decoder``, ``hw_device``, ``hw_device_path``,
``decoder``, ``sws_threads`` and ``drop_corrupt_frames``. No running RTSP
server is needed. The encoder remains the ``rtsp`` publisher, which can
offer both URL and video without duplicating encoding work.

Limitations and recovery
------------------------

* The initial implementation supports Annex B H.264/H.265 without B
  pictures. Use periodic random-access pictures: the integrated encoder
  rejects intra refresh when recording is enabled. For IP cameras, select
  a compatible encoding mode with periodic keyframes. Detected B pictures
  are not recorded, and dependent pictures are suppressed until recovery.
* The output waits for a random-access picture and caches parameter sets
  per stream. Configuration accompanies keyframes so a new recording or
  seek can recover at a subsequent keyframe even when the camera only
  advertises configuration in SDP.
* A bounded worker queue (120 pending pictures, 64 MiB) isolates DDS publish
  latency from live encoding and RTSP reception. On overflow pending data is
  dropped and publication waits for a new keyframe. A reliable topic is not
  a guarantee against upstream loss, recorder overload, or all incomplete
  RTP pictures. TCP is preferred for recording across lossy links.
* A new subscriber joining an already-publishing video topic may receive
  dependent pictures before the next keyframe. The ROS playback plugin
  waits for random access; other viewers may display a startup decoding
  error. Bag splits and seeks likewise need the next suitable keyframe.
* Video encoding is lossy; it is not a replacement for lossless image or
  metric depth recording when pixel accuracy is essential.
