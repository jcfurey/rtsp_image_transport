****************************
RTSP Image Transport for ROS
****************************

Overview
========

This package allow ROS nodes to publish and subscribe image topics using the
`Real Time Streaming Protocol (RTSP)`_. Unlike regular `image_transport`_
plugins, the ``rtsp_image_transport`` does not transmit image data in-band. The
publisher merely publishes a latched `std_msgs/String`_ message with the URL of
an :RFC:`2326` compliant RTSP video stream server, from where the actual image
data is served. The subscriber will listen for URLs on the ROS topic and
automatically (re-)connect to the corresponding location.

The `bidirectional audit report <AUDIT.md>`_ records the reliability fixes,
regression coverage, throughput measurements, and remaining validation limits.

Use Cases
=========

``rtsp_image_transport`` is intended for streaming live videos to one or more
users. The RTSP server supports multicast transmission, so it will potentially
save a huge amount of bandwidth if many clients are viewing the same video
stream.

The ``rtsp_image_transport`` plugin is compatible with many commercially
available IP cameras. You can use the ``publish_rtsp_stream`` node to create an
image topic with RTSP transport that reuses the existing RTSP stream.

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

ROS Image Topic to RTSP
=======================

The package includes ready-to-run Jazzy launch YAMLs for the other direction:
encoding a regular ``sensor_msgs/Image`` topic and serving it to native RTSP
clients. H.264 is the broadly compatible choice::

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

``keyframe_interval`` (int, default ``0``) sets the frames between key frames,
``0`` meaning one per second from ``expected_framerate``. Shortening it costs
bandwidth and lets a client that joins mid-stream start sooner. It is *not* a
remedy for packet loss: measured against uniform random loss it made no
reliable difference, plausibly because a key frame spans many packets and a
damaged one poisons the whole group that follows.

``intra_refresh`` (bool, default ``false``) is the setting that does help
there. It sweeps a band of intra macroblocks across the picture instead of
sending periodic key frames, so there is no single large indispensable frame
whose loss corrupts everything after it. Measured on a 640x480 H.264 stream,
frames delivered per run::

    packet loss    intra_refresh off    intra_refresh on
    1%              median 24%           median 79%
    2%              median 18%           median 57%

The medians understate it. Without intra refresh the runs at 2% loss ranged
from 3% to 88% of frames — the stream either survived or died depending on
where an unlucky packet landed; with it, every run landed between 53% and 72%.

It is off by default because it costs bitrate for the same quality, and on a
bandwidth-limited link more bits mean more lost packets. Turn it on when the
link loses packets and has headroom to spare::

  ros2 launch rtsp_image_transport ros_to_rtsp_h264.launch.yaml \
      input_topic:=/camera/image_raw intra_refresh:=true

.. warning::

   With no periodic key frame, a client joining a stream that is *already
   running* has nothing to start from and must wait out a full sweep before
   its picture is complete. Continuous encoding begins when the first client connects, so
   that client still gets a key frame and is unaffected. A decoder-level late
   join after the initial IDR is covered by the regression suite; the untested
   end-to-end case is a **second simultaneous RTSP viewer**, or any
   **multicast** receiver.

   The loss measurements above still used a single viewer. Verify the actual
   server and network path before relying on ``intra_refresh`` with more than
   one viewer at a time.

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
encoder does no work. A native RTSP PLAY request activates the subscription in
about 10 ms; disconnecting the last client releases it again. Merely reading
the URL once therefore does not leave a high-bandwidth raw subscription or GPU
encoder running.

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
  ros2 launch rtsp_image_transport lucid_rtsp.launch.py serial_number:=220903154

Run one capture command for the attached camera, then use ``play_rtsp`` in
another terminal. Vendor drivers and SDKs are optional. The `camera profile
guide <docs/camera_profiles.rst>`_ documents color-only RealSense settings,
optional native YUYV, native Lucid formats, GigE packet controls, parameter
overrides, existing camera applications, and the hardware-validation limits.

USB ZED Capture and Playback
===========================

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
physical display latency are additional. No Nautilus workspace is required.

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
      output_topic:=/camera/image_raw

It is configured for latency throughout: RTP over UDP with a 2 MB receive
buffer, minimal decoder buffering, and best-effort depth-1 output QoS, since a
consumer that has fallen behind on live video wants the newest frame rather
than a replay of the one it missed. ``max_latency`` and ``rtp_over_tcp`` are
launch arguments; see `Latency`_ and `RTP transport and packet loss`_.

The launch file also exposes ``frame_id``, ``timestamp_source``,
``use_sim_time``, ``low_latency``, ``timeout`` and the reconnect delays. For a
camera whose clock is not synchronized with ROS, use receive timestamps::

  ros2 launch rtsp_image_transport rtsp_to_ros.launch.yaml \
      input_topic:=/camera/image/rtsp output_topic:=/camera/image_raw \
      frame_id:=camera_optical_frame timestamp_source:=1

The input is the URL topic, so it works equally with a stream advertised by
``publish_rtsp_stream`` from an IP camera.

Multiple Video Subsessions
==========================

This Nautilus fork adds the subscriber parameter ``video_subsession``. It is a
zero-based index over supported video subsessions in SDP order and defaults to
``0`` for upstream-compatible behavior. For an ``image_transport republish``
input named ``in``, select the second video subsession with
``-p in.rtsp.video_subsession:=1``.

You do not have to guess the index. Whenever the subscriber connects, it logs
every video subsession the server offers, together with codec and (if the SDP
announces them) resolution and frame rate::

  [/camera0] RTSP stream offers 3 video subsession(s):
      #0 H.265 1920x1080 @30Hz, #1 H.264 1024x600, #2 H.264 640x360

Only the selected subsession is set up, so no RTP sockets are allocated and no
bandwidth is consumed for the streams you are not watching. If the requested
index does not exist, or the server refuses it, the subscriber warns and falls
back to the remaining subsessions in SDP order instead of failing outright.

Changing ``video_subsession`` at runtime reconnects the client to the newly
selected stream.

The fork also handles H.265 SDP initialization correctly by prepending the
separate ``sprop-vps``, ``sprop-sps``, and ``sprop-pps`` parameter sets defined
by RFC 7798. Upstream treated H.265 like H.264 and looked only for the combined
``sprop-parameter-sets`` attribute, leaving some HEVC decoders without the
configuration needed to decode the first keyframe.

Connection recovery
===================

``reconnect_policy`` now defaults to ``3`` for live cameras. The policies are
cumulative: ``0`` never retries, ``1`` retries handshake, media and control-response timeouts, ``2`` also retries
connection/setup/decoder failures, and ``3`` also reconnects after normal stream
termination. Set ``0`` for finite recordings that should end once.

``timeout`` (seconds, default ``2.0``) supervises both the RTSP handshake and
loss of RTP traffic. Retries use wall time and exponential backoff between
``reconnect_minwait`` (``0.1`` s) and ``reconnect_maxwait`` (``30.0`` s).
Backoff resets after a picture is decoded, so a camera that accepts PLAY but
sends no usable images cannot keep retries at the shortest interval. Changing
``reconnect_policy`` at runtime cancels or resumes pending retries immediately;
changing an unrelated parameter preserves the current backoff.

RTSP keepalives run at half the server's advertised session timeout (30 seconds
when none is advertised). The client sends an empty GET_PARAMETER and falls
back to OPTIONS if the camera rejects it. A missing control response fails the
session and follows the timeout retry policy, independently of the RTP watchdog.
Setting ``timeout:=0`` disables the handshake/media watchdog while keepalives
continue supervising the control session.

A changed URL discards the old session's queued pictures and decoder. Changes
to decoder selection also establish a fresh session so cameras that supply
codec configuration only in SDP can recover. Changing ``sws_threads`` continues
to take effect without reconnecting.

Hardware Accelerated Decoding
=============================

The subscriber decodes on the GPU whenever it can. At connect time it works
through the ways this machine could decode the stream and uses the first that
works:

1. the native FFmpeg decoder driven by a hardware device (NVDEC/CUDA, VAAPI,
   Quick Sync, VDPAU, Vulkan, VideoToolbox, D3D11VA), which is preferred
   because all streams then share a single GPU context;
2. a standalone hardware decoder (``h264_cuvid``, ``hevc_qsv``, ``*_rkmpp``,
   ``*_v4l2m2m``);
3. the software decoder.

Which one it settled on is logged when decoding starts::

  [/camera0] start decoding H.265 with hevc + cuda from rtsp://...

Devices are probed once per process, only when hardware decoding is actually
wanted, and the result is shared by every stream. If none of them work the
subscriber says so and lists what the machine does have, so a missing driver
does not turn into a silent performance cliff::

  [/camera0] no hardware decoder available, decoding in software
             (hardware devices on this machine: vaapi)

Decoded frames are copied out of GPU memory into the ROS image message; the
colour conversion that follows is multi-threaded (see `Latency`_ below).

Parameters
----------

``use_hw_decoder`` (bool, default ``true``)
    Master switch. Set to ``false`` to decode in software.

``hw_device`` (string, default ``auto``)
    ``auto`` tries every device in the order above. ``none`` is equivalent to
    ``use_hw_decoder:=false``. Any other value pins a specific FFmpeg device
    type: ``cuda``, ``vaapi``, ``qsv``, ``vdpau``, ``drm``, ``vulkan``,
    ``videotoolbox`` or ``d3d11va``. An unusable value is reported along with
    the list your FFmpeg build supports.

``hw_device_path`` (string, default empty)
    Which adapter to use when the machine has more than one. For VAAPI and
    Quick Sync this is a DRM render node such as ``/dev/dri/renderD128``; for
    CUDA it is a device index. Empty lets FFmpeg pick.

``decoder`` (string, default empty)
    Pins one FFmpeg decoder by name, e.g. ``hevc_cuvid`` or ``h264_qsv``.
    Mostly useful for debugging: unlike the automatic selection, a pinned
    decoder is *not* silently replaced if it fails.

If a hardware decoder opens successfully but then fails to decode — an
unsupported profile, a busy or reset GPU — the subscriber logs a warning and
continues with the next option rather than dropping the stream::

  [/camera0] failed to send bitstream packet to decoder: ...; falling back to hevc (software)

The same applies when a device opens but turns out not to implement the
stream's profile, which is the usual outcome for 10 bit or 4:2:2 video on an
iGPU. That case used to decode on the CPU while still reporting the stream as
hardware accelerated, so the only symptom was a busy core. It now moves to the
next candidate — often a different GPU path that does support the profile, and
only then software::

  [/camera0] hevc + vaapi cannot decode this stream (it offers yuv420p10le, not vaapi); trying the next decoder

Whatever it settles on, the decoder named in the ``start decoding`` line is the
one actually running.

Supported codecs are listed under `Supported Formats`_. Availability of a
hardware path for any given one depends on your GPU and FFmpeg build; the
subscriber only offers combinations that FFmpeg reports as supported, so an
unavailable one costs nothing at runtime.

Intel integrated graphics
-------------------------

Intel iGPUs are reached either through VAAPI or through Quick Sync, and the
stock Ubuntu FFmpeg build supports both for H.264, H.265, VP8, VP9, AV1,
MPEG-2, MPEG-4 and MJPEG. Install the driver and, for Quick Sync, the runtime::

  sudo apt install intel-media-va-driver-non-free libmfx-gen1.2

``vainfo`` should then list the profiles your GPU can decode. Nothing else is
needed: ``hw_device:=auto`` finds the render node on its own, and VAAPI is
tried before Quick Sync because it needs no extra runtime.

On Linux, Quick Sync is layered on VAAPI, so the subscriber derives the Quick
Sync device from the VAAPI one it already has rather than opening the GPU a
second time. If a machine has both an Intel iGPU and a discrete card, point
``hw_device_path`` at the render node you want::

  -p in.rtsp.hw_device:=vaapi -p in.rtsp.hw_device_path:=/dev/dri/renderD128

Note that a container needs the render node passed through
(``docker run --device /dev/dri``) and the user must be in the ``render``
group; otherwise the device probe fails and decoding quietly stays in
software, which the log will say.

Latency
=======

The subscriber decodes with minimal buffering by default. The ``low_latency``
parameter controls this: it makes the decoder emit each frame as soon as it is
complete rather than holding it in the reordering buffer, and it keeps FFmpeg
from using frame-level multithreading, which delays output by roughly one frame
per worker thread.

Completed access units wake the ROS executor through a guard condition. This
also works with the image_transport node-interface API and removes its former
2 ms polling timer, including 500 idle timer callbacks per second per stream.

Set ``-p in.rtsp.low_latency:=false`` if your source encodes B-frames and you
see frames arriving out of order; you trade a few frames of latency for correct
presentation order. Live IP camera streams almost never need this.

When the decoder cannot keep up, the subscriber progressively drops frames
before decoding them, so the pipeline catches up instead of drifting further
behind. ``max_latency`` (float, default ``0.2`` s) is the budget that ladder
works to: non-intra frames are dropped once their receive age reaches ``max_latency``,
non-key frames at twice that, and everything at four times.

Receive age uses a steady clock, independently of the image header stamp, so
pausing or jumping simulated time does not hide queued work. With dropping
enabled, the receive queue also retains at most 120 access units or 64 MiB,
keeping the initial codec parameter sets and the newest pending pictures.
Each executor callback handles at most 16 access units and yields after an
8 ms processing budget (a single decode or image callback can take longer).

Because the queue settles on whichever rung matches the shortfall, this
parameter is what steady-state latency converges to whenever the decoder is
short of CPU — it is a latency budget, not a rarely-reached safety net. Lower
it for a tighter bound at the cost of more dropped frames, raise it to favour
smooth video over freshness, or set it to ``0`` to never drop and let latency
grow instead::

  ros2 run image_transport republish --ros-args \
      -p in_transport:=rtsp -p out_transport:=raw \
      -p in.rtsp.max_latency:=0.1 \
      -r in/rtsp:=/camera/image_h264/rtsp -r out:=/camera/image_raw

``sws_threads`` (integer, default ``4``) controls CPU threads used to convert
decoded pictures to BGR. Live changes take effect on the next converted image
without restarting the codec or waiting for another key frame. ``0`` uses all
available hardware threads on FFmpeg builds with threaded conversion support.

The publisher side is bounded the same way, per connected client: a client
whose link cannot carry the stream backs up its own send queue, and once that
queue spans more than 200 ms the oldest whole pictures are dropped rather than
letting that client fall ever further behind. Each client has its own source
and queue. The queue also has a 64 MiB byte budget and a 4096-NAL count budget;
individual access units larger than 16 MiB or 4096 NALs are dropped. A picture
already being sent is completed before older pending pictures are discarded. The Live555
socket dispatcher and the encoder are still shared by the clients.

The encoder's VBV buffer is a quarter of the target bitrate, which bounds how
far a single picture may overshoot its share of the link and therefore how
long one frame can occupy it.

The subscriber publishes per-access-unit timing observations on
``<base_topic>/timing``. Each observation pairs the first NAL's presentation
time, RTP timestamp, sender SSRC and RTCP synchronization state with the
completed picture's local receipt times. A separate worker publishes the
observations. If it falls behind, its queue retains the newest 100 pending
observations. Gaps in ``ingress_id`` can therefore occur during continuous
video delivery.


RTP transport and packet loss
=============================

The subscriber runs RTP on its own UDP sockets by default (``rtp_over_tcp``,
off), because for live video a late frame is worth less than a missing one.
TCP cannot drop: a lost segment stalls every byte queued behind it until the
retransmission arrives, and the viewer waits through that for data it is
already too late to display. On UDP the receiver waits for missing packets
according to Live555's reordering window. Set the subscriber parameter or
receive launch argument ``rtp_reorder_window_us`` to tune this wait. The
default, ``-1``, uses the installed Live555 default (100 ms on the tested
build). ``10000`` allows 10 ms for late packets, and ``0`` skips a detected gap
immediately. Shorter windows can discard more out-of-order packets. This wait
precedes the decoder's ``max_latency`` queue budget.

The subscriber asks for a 2 MB receive buffer on the RTP socket
(``rtp_buffer_size``), since the kernel default holds well under one HD frame
and would otherwise be the thing dropping datagrams. The kernel silently caps
the request at ``net.core.rmem_max``, and the log says so when it does::

    sysctl -w net.core.rmem_max=4194304

Measured on a 640x480 H.264 stream at 2 Mbit/s with packet loss injected below
TCP, latency from the sender's stamp to arrival:

===========  ==========  ========  =========  =========
Packet loss  Transport   p50 [ms]  p90 [ms]   max [ms]
===========  ==========  ========  =========  =========
1%           UDP              4.2      38-41    138-141
1%           TCP              4.5     80-112    253-256
5%           UDP              5.4        105        140
5%           TCP            47-75    211-228    423-616
===========  ==========  ========  =========  =========

UDP's worst case barely moves between 1% and 5% loss; what changes is how much
it drops (1% and 4.5% of NAL units). TCP delivers every byte at both rates and
pays entirely in time — at 5% even the median frame is tens of milliseconds
late, and the tail runs past half a second.

Set ``-p in.rtsp.rtp_over_tcp:=true`` to interleave RTP over the RTSP
connection instead. That is the right choice when artefacts cost more than
delay — a link losing enough packets to make the picture unusable, or a
recording — and for servers that will not serve RTP over UDP at all.

A lost datagram costs a slice. The subscriber still closes the access unit at
the RTP marker, and the decoder emits the damaged picture from the slices that
did arrive; the macroblocks the missing slice covered are never written. An
all-zero YUV block converts to BGR (0, 135, 0), so undamaged-looking loss would
show up as flat green bands across part of the image — see below for what is
done about that.

What happens to residual loss depends on the codec, because libavcodec's error
concealment only covers some of them. For H.264, MPEG-2, MPEG-4 and H.263 the
decoder reconstructs the missing macroblocks from the reference frame, and the
picture is published repaired.

H.265, VP8, VP9 and AV1 have no concealment in libavcodec at all, and no way to
report that a picture came out incomplete. For those the subscriber pre-fills
each frame before decoding, so anything the decoder never writes reads as black
rather than as a bright green band, and the leftover fill is what identifies the
damaged region afterwards. Costs about 1.6% of decoding time.

Set ``-p in.rtsp.drop_corrupt_frames:=true`` to discard damaged pictures instead
of publishing them, which trades artefacts for stutter — useful for consumers
that would rather see nothing than see wrong pixels. It works for every codec
listed above, concealed or not.

Frames decoded before the first key frame of a session are never published.
Connecting to a live stream lands mid-GOP, so those pictures reference data that
was never received and would otherwise be the first thing on screen.

Stalled decoders
----------------

Lost packets can leave an H.264 decoder rejecting every slice that follows —
libavcodec reports ``decode_slice_header error`` and no picture comes out — and
it does not reliably recover on its own. The session timeout cannot see this,
because RTP is still arriving normally; only the pictures have stopped.

``decoder_stall_timeout`` (float, default ``2.0`` s) is the watchdog for it.
Repeated decode errors count toward this timeout. On the first stall the
receiver flushes the decoder. A second stall without recovery starts a new
RTSP session to retrieve fresh SDP when ``reconnect_policy`` permits retries
after failure (2 or 3). Intentional queue drops and progress toward key-frame
acquisition suspend the watchdog. Set ``decoder_stall_timeout`` to ``0`` to
disable it.

The underlying cause was that the decoder had to guess where pictures began.
Both ends now mark access units properly — the server sets the RTP marker bit
on the last NAL unit of a picture rather than on every slice, and the
subscriber assembles whole access units before decoding — so the decoder is
handed one picture per packet and never has to infer a boundary. On a 640x480
H.264 stream that also halved p50 latency, from 11.2 ms to 5.8 ms, because a
picture arrives in one delivery rather than four to fifteen.

The decoder therefore does not set ``AV_CODEC_FLAG2_CHUNKS``. That flag means
an input packet may end between picture boundaries; retaining it after the
access-unit change made libavcodec infer boundaries again and could merge
adjacent multi-slice pictures, making them appear out of order.

Above roughly 1% packet loss H.264 still degrades badly, and that part is not
a defect: a damaged picture corrupts every frame referencing it until the next
key frame. Use TCP, or use H.265 — which holds 89-99% of frames throughout,
since one slice per picture means a lost packet costs that picture and nothing
after it.

Be careful reading any single measurement of a lossy H.264 stream. The failure
is bimodal rather than gradual, so runs of one unchanged configuration at 1%
loss delivered anywhere from 2.5% to 62% of frames. Comparisons there need
many repetitions to mean anything.


Quality of Service
==================

The transport topic ``<base topic>/rtsp`` carries a latched URL, not image
data, so the plugins pin three policies on it regardless of what is requested:
``RELIABLE``, ``TRANSIENT_LOCAL`` and ``KEEP_LAST`` with depth 1. A subscriber
that joins after the publisher started would otherwise never learn the stream
URL. Every other policy — deadline, lifespan, liveliness — is passed through
untouched.

The subscriber requires a URL publisher offering ``RELIABLE`` and
``TRANSIENT_LOCAL``. A URL publisher can serve readers requesting weaker
policies, although a volatile reader misses URLs published before it joined.
Both plugins report incompatible QoS rather than leaving a silent black screen::

  [/camera0] the RTSP URL publisher offers an incompatible QoS policy (3);
             this transport needs RELIABLE and TRANSIENT_LOCAL, so no video will arrive

The QoS of the *image* topic your subscriber callback is fed from is yours to
choose as usual; it is unrelated to the URL topic.

ROS Time and Simulated Time
===========================

RTSP timing is wall clock timing: RTP and RTCP carry the sender's real time,
and ROS time is something else entirely under ``use_sim_time``. The plugins
translate between the two rather than assuming they are the same.

Subscriber
----------

``timestamp_source`` (int, default ``2``)
    Where the stamp on a decoded image comes from.

    ``0`` — the sender's clock, recovered from RTCP. Best when the camera is
    NTP synchronised, since it is the actual capture time.

    ``1`` — the node clock when the frame arrives. Always in the node's own
    time base, at the cost of network jitter.

    ``2`` (automatic) — sender clock on a node running on wall clock time,
    time of reception when simulated time is in use.

The default matters: with ``use_sim_time`` the rest of the system works in
simulated time, and images stamped with a camera's wall clock would be years
away from it. Every TF lookup and message filter downstream would reject them.

Publisher
---------

Image stamps are mapped onto a strictly increasing wall clock timeline before
they reach RTP, so simulated time starting near zero no longer produces RTCP
sender reports dated 1970. When the ROS clock jumps — a bag looping, a
simulation reset — the timeline is re-anchored and the stream carries on::

  [/camera0] image time stamps jumped, re-anchoring the RTP timeline

Forward stamp jumps exceeding elapsed wall time by more than five seconds are
also re-anchored, so skipping forward in a bag does not leave a playback hole.
Restarting the encoder within the same RTSP session preserves the timeline.
Unset or repeated image stamps use wall-time pacing, with throttled logging.

Frame pacing is taken from the gap between consecutive images rather than from
a fixed origin, so a clock that jumps backwards does not convince the encoder
that the stream suddenly runs at 300 fps.

Reconnect back-off and the session timeout deliberately use wall clock timers:
a network retry should not stall because a simulation is paused.

Recording and Playback
======================

Recording ``<base topic>/rtsp`` captures the stream URL, not the video, and
replaying it points the subscriber at a server that is no longer there. To put
the actual images in a bag, decode them first::

  ros2 run image_transport republish rtsp raw \
      --ros-args --remap in/rtsp:=/camera/image/rtsp --remap out:=/camera/image/raw
  ros2 bag record /camera/image/raw

The raw topic then plays back like any other, and the ROS time handling above
is what makes that work in a system running on ``--clock``.

If you do end up replaying a recorded URL topic, set
``-p in.rtsp.reconnect_policy:=0`` so the subscriber does not spend the session
retrying a stream that no longer exists.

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

Building
========

The package uses `ament_cmake_auto`_, so the dependencies are declared once in
``package.xml``. Besides those it needs `live555_vendor`_ and the FFmpeg
development libraries::

  sudo apt install libavcodec-dev libavformat-dev libavutil-dev libswscale-dev
  colcon build --packages-select rtsp_image_transport

The two helper nodes install to ``lib/rtsp_image_transport``, so they can be
started with ``ros2 run``::

  ros2 run rtsp_image_transport publish_rtsp_stream rtsp://<url> \
      --ros-args --remap image:=<image topic>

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
suite passes on a headless build server and exercises the GPU paths where one
is present.

Limitations
===========

If the image source is not a continuous video stream with roughly constant
frame rate, you may experience problems such as session timeouts or degraded
image quality.

``rtsp_image_transport`` is not suitable for image data that is to be consumed
by image processing algorithms. The lossy compression introduces artifacts
which may not be visible to the human eye but interfere with many algorithms
nevertheless.

You cannot use `rosbag2`_ to record data from ``rtsp_image_transport``
directly; you will just end up with a bunch of useless URL string messages.
See `Recording and Playback`_ for the way around that.

Supported Formats
=================

``rtsp_image_transport`` uses the `Live555`_ library for its RTSP server and
client implementation and the `FFmpeg`_ library for video compression. Starting
with FFmpeg 4, some codecs are hardware acceleratable. The following table
summarizes the options, subject to availability in your FFmpeg version and
compatible hardware:

+------------+----------+----------+-----------+----------+----------+
|            | Software | NVIDIA   | QSV [2]_  | VAAPI    | OMX      |
+============+==========+==========+===========+==========+==========+
| H.264      | Yes      | Yes      | Yes       | Yes      | Encoding |
+------------+----------+----------+-----------+----------+----------+
| H.265      | Yes      | Yes      | Yes       | Yes      | No       |
+------------+----------+----------+-----------+----------+----------+
| MPEG-4     | Yes      | Decoding | No        | Encoding | No       |
+------------+----------+----------+-----------+----------+----------+
| MPEG-2 [1]_| Decoding | Decoding | Decoding  | Decoding | No       |
+------------+----------+----------+-----------+----------+----------+
| H.263 [1]_ | Decoding | No       | No        | No       | No       |
+------------+----------+----------+-----------+----------+----------+
| VP8        | Yes      | Decoding | Decoding  | Yes      | No       |
+------------+----------+----------+-----------+----------+----------+
| VP9        | Yes      | Decoding | Yes       | Yes      | No       |
+------------+----------+----------+-----------+----------+----------+
| AV1        | Yes      | Decoding | Yes       | Yes      | No       |
+------------+----------+----------+-----------+----------+----------+
| MJPEG [1]_ | Decoding | Decoding | Decoding  | Decoding | No       |
+------------+----------+----------+-----------+----------+----------+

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
