"""Record real H.264/H.265 video topics with rosbag2, then play offline."""
# SPDX-License-Identifier: Apache-2.0
from contextlib import contextmanager
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage, Image


@contextmanager
def process(tmp_path, name, *args):
    path = tmp_path / f'{name}.log'
    env = os.environ.copy()
    env.pop('ROS_HOSTNAME', None)
    env['ROS_IP'] = '127.0.0.1'
    with path.open('w') as log:
        child = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                 start_new_session=True, env=env)
        try:
            yield child
        finally:
            stop(child)


def stop(child):
    if child.poll() is None:
        os.killpg(child.pid, signal.SIGINT)
        try:
            child.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()


def wait_for(node, condition, timeout=15, action=lambda: None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        action()
        rclpy.spin_once(node, timeout_sec=0.025)
        if condition():
            return True
        time.sleep(0.025)
    return condition()


def nal_types(data, codec):
    data = bytes(data)
    found = set()
    for n in range(len(data) - 3):
        if data[n:n + 3] == b'\x00\x00\x01':
            found.add(data[n + 3] & 31 if codec == 'H264' else (data[n + 3] >> 1) & 63)
    return found


def read_bag(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    topics = reader.get_all_topics_and_types()
    assert len(topics) == 1
    assert topics[0].type == 'sensor_msgs/msg/CompressedImage'
    messages = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        messages.append(deserialize_message(data, CompressedImage))
    return messages


@pytest.mark.parametrize('mode,codec', [('source', 'H264'), ('bridge', 'H265'), ('subscriber', 'H264')])
def test_record_and_play_without_rtsp_server(tmp_path, mode, codec):
    encoders = subprocess.check_output(['ffmpeg', '-hide_banner', '-encoders'], text=True)
    if ('libx264' if codec == 'H264' else 'libx265') not in encoders:
        pytest.skip(f'No software {codec} encoder')
    rclpy.init(args=[])
    node = rclpy.create_node('recording_test')
    prefix = f'/recording_test_{mode}'
    source_topic, url_topic = prefix + '/image_raw', prefix + '/image/rtsp_url'
    video_topic = prefix + '/image/rtsp_video'
    replay_topic, decoded_topic = prefix + '/replay/rtsp_video', prefix + '/decoded'
    raw_pub = node.create_publisher(Image, source_topic, 10)
    capture_stamps = set()
    seq = 0

    def push():
        nonlocal seq
        img = Image()
        img.width, img.height, img.step = 160, 120, 480
        img.encoding = 'bgr8'
        img.header.frame_id = 'camera_optical'
        # Deliberate non-wall-clock stamp to detect accidental RTP remapping.
        img.header.stamp.sec = 100 + seq // 20
        img.header.stamp.nanosec = (seq % 20) * 50_000_000
        img.data = bytes([seq % 128, 100, 180]) * (160 * 120)
        capture_stamps.add((img.header.stamp.sec, img.header.stamp.nanosec))
        seq += 1
        raw_pub.publish(img)

    args = ['ros2', 'run', 'image_transport', 'republish', '--ros-args',
            '-p', 'in_transport:=raw', '-p', 'out_transport:=rtsp',
            '-p', f'out.rtsp.codec:={codec}',
            '-p', 'out.rtsp.use_hw_encoder:=false',
            '-p', 'out.rtsp.expected_framerate:=20',
            '-p', 'out.rtsp.keyframe_interval:=10',
            '-p', f'out.rtsp.publish_compressed_video:={str(mode == "source").lower()}',
            '-r', f'in:={source_topic}', '-r', f'out/rtsp:={url_topic}']
    bag = tmp_path / 'video_bag'
    live_images = []
    restarted_at = None
    try:
        with process(tmp_path, 'encoder', *args) as encoder:
            if mode == 'source':
                assert wait_for(node, lambda: node.count_publishers(video_topic) > 0, action=push)
                # No URL subscriber or viewer. Initial SDP priming must finish
                # before the recorder creates demand on its own.
                # Discovery can be slower than the one-image priming phase.
                # Publish a few frames before observing the steady idle state.
                prime_until = time.monotonic() + 1
                while time.monotonic() < prime_until:
                    push()
                    rclpy.spin_once(node, timeout_sec=0.025)
                    time.sleep(0.025)
                assert wait_for(node, lambda: raw_pub.get_subscription_count() == 0, action=push)

            if mode == 'bridge':
                receiver_args = ['ros2', 'run', 'rtsp_image_transport', 'rtsp_to_video', '--ros-args',
                                 '-p', 'frame_id:=camera_optical', '-p', 'timestamp_source:=1',
                                 '-r', f'in/rtsp:={url_topic}', '-r', f'out/rtsp_video:={video_topic}',
                                 '-r', f'out/timing:={prefix}/timing']
            elif mode == 'subscriber':
                # Decoded ROS consumers and the recorder share one RTSP client.
                live_sub = node.create_subscription(
                    Image, prefix + '/live_decoded', live_images.append,
                    QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
                receiver_args = ['ros2', 'run', 'image_transport', 'republish', '--ros-args',
                                 '-p', 'in_transport:=rtsp', '-p', 'out_transport:=raw',
                                 '-p', 'in.rtsp.use_hw_decoder:=false',
                                 '-p', 'in.rtsp.rtp_over_tcp:=true',
                                 '-p', 'in.rtsp.frame_id:=camera_optical', '-p', 'in.rtsp.timestamp_source:=1',
                                 '-p', 'in.rtsp.publish_compressed_video:=true',
                                 '-r', f'in/rtsp:={url_topic}', '-r', f'out:={prefix}/live_decoded']
            else:
                receiver_args = None

            def record():
                assert wait_for(node, lambda: node.count_publishers(video_topic) > 0, action=push)
                with process(tmp_path, 'record', 'ros2', 'bag', 'record', '-s', 'mcap',
                             '-o', str(bag), '--topics', video_topic, '--disable-keyboard-controls') as recorder:
                    assert wait_for(node, lambda: node.count_subscribers(video_topic) > 0, action=push)
                    assert wait_for(node, lambda: raw_pub.get_subscription_count() > 0, action=push)
                    def capture(duration, source):
                        end = time.monotonic() + duration
                        while time.monotonic() < end:
                            push()
                            rclpy.spin_once(node, timeout_sec=0.025)
                            time.sleep(0.025)
                            assert recorder.poll() is None
                            assert source.poll() is None
                    if mode == 'bridge':
                        nonlocal restarted_at
                        capture(2, encoder)
                        stop(encoder)
                        time.sleep(0.2)
                        # New RTSP server and a new latched URL while the bag
                        # recorder and bridge remain running.
                        restarted_at = node.get_clock().now().nanoseconds
                        with process(tmp_path, 'restarted_encoder', *args) as restarted:
                            assert wait_for(node, lambda: raw_pub.get_subscription_count() > 0, action=push)
                            capture(4, restarted)
                    elif mode == 'source':
                        # Recorder alone has already activated the encoder.
                        # A second (RTSP) consumer must keep it active after
                        # the bag recorder disconnects.
                        viewer_topic = prefix + '/viewer/rtsp_video'
                        viewed = []
                        viewer_sub = node.create_subscription(CompressedImage, viewer_topic, viewed.append, 10)
                        with process(tmp_path, 'viewer', 'ros2', 'run', 'rtsp_image_transport', 'rtsp_to_video',
                                     '--ros-args', '-r', f'in/rtsp:={url_topic}',
                                     '-r', f'out/rtsp_video:={viewer_topic}',
                                     '-r', f'out/timing:={prefix}/viewer/timing') as viewer:
                            assert wait_for(node, lambda: len(viewed) >= 2, action=push)
                            capture(4, encoder)
                            stop(recorder)
                            count = len(viewed)
                            assert wait_for(node, lambda: len(viewed) >= count + 10, action=push)
                            assert viewer.poll() is None
                            assert raw_pub.get_subscription_count() > 0
                        node.destroy_subscription(viewer_sub)
                    else:
                        capture(4, encoder)
                if mode == 'source':
                    assert wait_for(node, lambda: raw_pub.get_subscription_count() == 0, action=push)

            if receiver_args:
                with process(tmp_path, 'receiver', *receiver_args) as receiver:
                    record()
                    assert receiver.poll() is None
            else:
                record()
            if mode == 'subscriber':
                assert len(live_images) >= 10
                node.destroy_subscription(live_sub)

        # Shutdown of every RTSP server/receiver occurs before replay.
        messages = read_bag(bag)
        assert len(messages) >= 15
        keys = 0
        for msg in messages:
            assert msg.format == codec.lower()
            assert msg.header.frame_id == 'camera_optical'
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if mode == 'source':
                assert stamp in capture_stamps
            types = nal_types(msg.data, codec)
            key = 5 in types if codec == 'H264' else bool(types.intersection(range(16, 22)))
            if key:
                keys += 1
                assert ({7, 8} if codec == 'H264' else {32, 33, 34}).issubset(types)
        assert keys >= 2
        if mode == 'bridge':
            after_restart = [msg for msg in messages if
                             msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec > restarted_at]
            assert len(after_restart) >= 10
            assert nal_types(after_restart[0].data, codec).intersection(range(16, 22))

        # Use the ordinary image_transport republisher, not a custom bag reader.
        decoded = []
        sub = node.create_subscription(
            Image, decoded_topic, decoded.append,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        with process(tmp_path, 'decoder', 'ros2', 'run', 'image_transport', 'republish',
                     '--ros-args', '-p', 'in_transport:=rtsp_video', '-p', 'out_transport:=raw',
                     '-p', 'in.rtsp_video.use_hw_decoder:=false',
                     '-r', f'in/rtsp_video:={replay_topic}', '-r', f'out:={decoded_topic}') as decoder:
            assert wait_for(node, lambda: node.count_subscribers(replay_topic) > 0)
            with process(tmp_path, 'play', 'ros2', 'bag', 'play', str(bag),
                         '--remap', f'{video_topic}:={replay_topic}', '--delay', '1.0',
                         '--disable-keyboard-controls') as player:
                assert wait_for(node, lambda: len(decoded) >= 10, timeout=15)
                assert decoder.poll() is None
                wait_for(node, lambda: player.poll() is not None, timeout=15)
        stamps = {(msg.header.stamp.sec, msg.header.stamp.nanosec) for msg in messages}
        assert all(img.width == 160 and img.height == 120 and img.encoding == 'bgr8' and
                   img.header.frame_id == 'camera_optical' and
                   (img.header.stamp.sec, img.header.stamp.nanosec) in stamps for img in decoded)
        node.destroy_subscription(sub)
    except Exception:
        for log in tmp_path.glob('*.log'):
            print(f'--- {log.name} ---\n{log.read_text()[-12000:]}')
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()
