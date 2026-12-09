^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rtsp_image_transport
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Add opt-in H.264/H.265 compressed video topics using standard ROS messages,
  standalone RTSP recording, and image_transport bag playback.
* Add hardware-accelerated decoding, software fallback, and native-format
  image encoding without an OpenCV dependency.
* Improve access-unit framing, RTSP session recovery, keepalives, per-client
  queues, and low-latency playback.
* Add video subsession selection, private credential files, configurable
  RTP transport, and keyframe/intra-refresh controls.
* Support simulated time, source timing observations, QoS, demand-driven
  encoding, and the image_transport node-interface API.
* Add ROS/RTSP bridge launch files, optional camera profiles, regression tests,
  and standalone measurement programs.

2.0.2 (2026-05-25)
------------------
* Drop obsolete display_picture_number
* Add ROS Lyrical to CI workflow
* Drop obsolete reordered_opaque
  The variable was set but never used anyway
* Contributors: Timo Röhling

2.0.1 (2025-07-30)
------------------
* Drop support for pre-Jazzy Waitable API
* Add ROS Kilted to CI
* Update links in README.rst for ROS 2
* Add preliminary AV1 support (once implemented in live555)
* Add popular aliases for codec names
* Rename parameter bit_rate to target_bitrate
  (`#2 <https://github.com/fkie/rtsp_image_transport/issues/2>`_)
* Contributors: Timo Röhling

2.0.0 (2025-06-04)
------------------
* Initial ROS 2 port
* Contributors: Timo Röhling
