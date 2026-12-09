Transport configuration and tuning
==================================

See the `README <../README.rst>`_ for launch commands and supported formats.

Multiple Video Subsessions
==========================

The subscriber parameter ``video_subsession`` is a zero-based index over
supported video subsessions in SDP order and defaults to ``0`` (the first).
For an ``image_transport republish`` input named ``in``, select the second video subsession with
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

The receiver uses H.265 VPS/SPS/PPS parameter sets from SDP when available,
including streams that do not repeat configuration in-band (RFC 7798).

Connection recovery
===================

``reconnect_policy`` defaults to ``3`` for live cameras. The policies are
cumulative: ``0`` never retries, ``1`` retries handshake, media and
control-response timeouts, ``2`` also retries connection/setup/decoder
failures, and ``3`` also reconnects after normal stream termination. Set ``0`` for finite recordings that should end once.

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
   because streams on the same device can share a GPU context;
2. a standalone hardware decoder (``h264_cuvid``, ``hevc_qsv``, ``*_rkmpp``,
   ``*_v4l2m2m``);
3. the software decoder.

Which one it settled on is logged when decoding starts::

  [/camera0] start decoding H.265 with hevc + cuda from rtsp://...

Live decoders share device contexts for each device type and adapter. The
last decoder releases its context; unsuccessful device probes are cached.
If no hardware candidate works, the subscriber reports software fallback
and lists available device types::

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

See the `supported formats table <../README.rst#supported-formats>`_. Availability of a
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
========

The subscriber decodes with minimal buffering by default. The ``low_latency``
parameter controls this: it makes the decoder emit each frame as soon as it is
complete rather than holding it in the reordering buffer, and it keeps FFmpeg
from using frame-level multithreading, which delays output by roughly one frame
per worker thread.

Completed access units wake the ROS executor through a guard condition. This
also works with the image_transport node-interface API without polling.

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

This budget governs queue dropping; it is not an end-to-end latency limit.
Lower it for freshness, raise it to favour smooth video, or set it to ``0``
to disable queue dropping::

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
TCP provides reliable, ordered delivery, but retransmissions can stall
subsequent data and add playback latency. On UDP the receiver waits for missing packets
according to Live555's reordering window. Set the subscriber parameter or
receive launch argument ``rtp_reorder_window_us`` to tune this wait. The
default, ``-1``, uses the installed Live555 default (100 ms on the tested
build). ``10000`` allows 10 ms for late packets, and ``0`` skips a detected gap
immediately. Shorter windows can discard more out-of-order packets. This wait
precedes the decoder's ``max_latency`` queue budget.

The subscriber asks for a 2 MiB receive buffer on the RTP socket
(``rtp_buffer_size``), since the kernel default holds well under one HD frame
and would otherwise be the thing dropping datagrams. The kernel silently caps
the request at ``net.core.rmem_max``, and the log says so when it does::

    sysctl -w net.core.rmem_max=4194304

In a loopback benchmark of a 640x480 H.264 stream at 2 Mbit/s with packet loss
injected below TCP, latency from the sender's stamp to arrival was:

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

A lost datagram can leave a picture missing one or more slices. If the
decoder produces an incomplete picture, unwritten all-zero YUV regions can
appear as green bands. For H.264, MPEG-2, MPEG-4 and H.263 software decoders,
error concealment can reconstruct missing macroblocks from reference frames.

For software decoders that may leave unwritten regions without reporting
corruption (H.265, VP8, VP9 and AV1), the subscriber pre-fills frames with
near-black luma and neutral chroma. A scan of the remaining fill helps
identify incomplete pictures. Detection is heuristic and does not inspect
hardware frame buffers.

Set ``-p in.rtsp.drop_corrupt_frames:=true`` to discard damaged pictures instead
of publishing them, which trades artefacts for stutter — useful for consumers
that would rather see nothing than see wrong pixels. It is not a guarantee
that every corrupted picture will be detected.

When joining a stream mid-GOP, the decoder normally withholds output while
waiting for a random-access picture, with a bounded startup fallback for
streams that do not provide periodic keyframes.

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

The server marks the last NAL unit of each access unit and the receiver
assembles access units before decoding, avoiding the need for FFmpeg to
infer picture boundaries from individual slices.

Packet loss can damage reference pictures and affect subsequent frames
until recovery; this applies to H.265 as well as H.264. Choose the codec,
keyframe settings and transport based on measurements of the actual link.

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

    ``0`` — the presentation time reported by Live555, using RTCP when
    available. Synchronize camera and receiver clocks before comparing
    timestamps; media presentation time is not necessarily exposure time.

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

Encoder tuning
==============

``keyframe_interval`` (int, default ``0``) sets the frames between key frames,
``0`` meaning one per second from ``expected_framerate``. Shorter intervals can
reduce startup and recovery time, but increase bitrate for comparable quality. They did not reliably improve delivery in the tested
uniform random-loss configuration.

``intra_refresh`` (bool, default ``false``) may improve recovery on lossy links
with encoders that support it. It progressively intra-codes regions of the
picture instead of sending periodic key frames. Measured on a 640x480 H.264 stream,
frames delivered per run::

    packet loss    intra_refresh off    intra_refresh on
    1%              median 24%           median 79%
    2%              median 18%           median 57%

Without intra refresh the measured runs at 2% loss ranged
from 3% to 88% of frames — the stream either survived or died depending on
where an unlucky packet landed; with it, every measured run landed between
53% and 72%.

It is off by default because it costs bitrate for the same quality, and on a
bandwidth-limited link more bits mean more lost packets. Turn it on when the
link loses packets and has headroom to spare::

  ros2 launch rtsp_image_transport ros_to_rtsp_h264.launch.yaml \
      input_topic:=/camera/image_raw intra_refresh:=true

.. warning::

   With no periodic key frame, a client joining a stream that is *already
   running* may need to wait through a full refresh cycle before its picture
   is usable. Continuous encoding begins when the first client connects, so
   that client starts at an initial key frame. A decoder-level late
   join after the initial IDR is covered by the regression suite; the untested
   end-to-end case is a **second simultaneous RTSP viewer**, or any
   **multicast** receiver.

   The loss measurements above still used a single viewer. Verify the actual
   server and network path before relying on ``intra_refresh`` with more than
   one viewer at a time.

Publisher parameters
====================

For an output named ``out``, prefix the following parameters with
``out.rtsp.``. These are plugin defaults; the example launch files override
some values.

.. list-table::
   :header-rows: 1

   * - Parameter
     - Default
     - Purpose
   * - ``codec``
     - H264
     - Video format.
   * - ``target_bitrate``
     - 1000000
     - Target bitrate in bits per second.
   * - ``expected_framerate``
     - 30
     - Expected source rate in frames per second.
   * - ``keyframe_interval``
     - 0
     - Frames between keyframes (0 uses the expected frame rate).
   * - ``intra_refresh``
     - false
     - Enable periodic intra refresh when supported.
   * - ``use_hw_encoder``
     - true
     - Prefer a hardware encoder.
   * - ``udp_port``
     - 0
     - RTSP TCP listening port (legacy parameter name; 0 selects a port).
   * - ``udp_packet_size``
     - 1396
     - UDP packet size limit in bytes.
   * - ``use_ip_multicast``
     - false
     - Serve RTP using IP multicast.
