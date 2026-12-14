"""``/get_camera_image`` on an idle robot (PR-2393).

PR-2306 throttles the colour timer to 1 Hz when the robot is idle.  The service
serves the cached frame, so on a cold start - or right after a pipeline rebuild
while idle-gated - it used to answer with an empty ``image_base64`` even though
the camera was healthy.  These tests pin the bounded, executor-safe refresh that
the callback now performs itself.
"""

from __future__ import annotations

import base64
import os
import sys
import time
import types
from unittest.mock import MagicMock, patch

sys.path.insert(0, os.path.dirname(__file__))
# Reuses the rclpy/depthai/std_msgs stubs that module installs before importing
# the camera package; importing it here keeps both files in one stub world.
import test_stereo_camera_optimization  # noqa: F401

from ros_packages.camera.oak_d_lite import stereo as camera_stereo
from ros_packages.camera.oak_d_lite.mjpeg_server import MjpegFrameBuffer
from ros_packages.camera.oak_d_lite.stereo import CameraNode

FAKE_JPEG = b"\xff\xd8\xff\xe0\x00\x10JFIF-idle\xff\xd9"


def _idle_node() -> CameraNode:
    """A node with no stream clients and no subscribers, as on an idle robot."""
    with patch.object(CameraNode, "__init__", lambda self: None):
        node = CameraNode()
    node.get_logger = MagicMock()
    node.get_clock = MagicMock()
    node.preview_width = 640
    node.preview_height = 480
    node.quality_factor = 80
    node.timer_period = 0.1
    # Cold cache: exactly the state that produced the empty response.
    node.current_jpeg_bytes = b""
    node.current_image = ""
    node.current_frame = None
    node.current_source_size = (0, 0)
    node.mjpeg_buffer = MjpegFrameBuffer()
    node.mjpeg_server = None
    node.compressed_publisher_ = MagicMock()
    node.compressed_publisher_.get_subscription_count.return_value = 0
    node.face_center_publisher_ = MagicMock()
    node.face_center_publisher_.get_subscription_count.return_value = 0
    node.depth_publisher_ = MagicMock()
    node.depth_publisher_.get_subscription_count.return_value = 0
    node.hand_decoder_queue = None
    node.imitation_queue = None
    node.nn_queues = {}
    node._pending_nn_packets = {}
    node.hand_palm_queue = None
    node.hand_roi_queue = None
    node._hand_warnings = set()
    node._pending_color_packet = None
    # Idle throttling is armed: the next timer tick is up to 1 s away.
    node._last_idle_frame_monotonic = 1.0
    node._last_camera_service_monotonic = 0.0
    node._pipeline_lock = camera_stereo.threading.RLock()
    return node


def _jpeg_packet():
    packet = MagicMock()
    packet.getData.return_value = FAKE_JPEG
    return packet


def test_idle_cold_cache_serves_frame_even_when_idle_tick_is_gated(monkeypatch):
    """The idle skip must not decide the service answer any more."""
    node = _idle_node()
    node.queue = MagicMock()
    node.queue.tryGet.return_value = _jpeg_packet()
    # 0.05 s after the last idle frame, so PR-2306 would skip this timer tick.
    node._last_idle_frame_monotonic = 1000.0
    monkeypatch.setattr(camera_stereo.time, "monotonic", lambda: 1000.05)
    assert node._should_skip_idle_frame_tick(1000.05) is True

    response = types.SimpleNamespace(image_base64="")
    out = node.get_camera_image_callback(None, response)

    assert out.image_base64 != ""
    assert base64.b64decode(out.image_base64) == FAKE_JPEG
    assert out.image_base64 == node.current_image


def test_idle_cold_cache_polls_until_the_queue_delivers_a_frame():
    """A freshly rebuilt pipeline needs a moment before the first packet lands."""
    node = _idle_node()
    node.queue = MagicMock()
    node.queue.tryGet.side_effect = [None, None, _jpeg_packet()]

    response = types.SimpleNamespace(image_base64="")
    out = node.get_camera_image_callback(None, response)

    assert base64.b64decode(out.image_base64) == FAKE_JPEG
    assert node.queue.tryGet.call_count == 3


def test_idle_cold_cache_waits_only_a_bounded_time_without_frames():
    """A camera that never delivers must not hold the single-threaded executor."""
    node = _idle_node()
    node.queue = MagicMock()
    node.queue.tryGet.return_value = None

    response = types.SimpleNamespace(image_base64="")
    started = time.monotonic()
    out = node.get_camera_image_callback(None, response)
    elapsed = time.monotonic() - started

    assert out.image_base64 == ""
    assert elapsed >= camera_stereo.CAMERA_SERVICE_FRAME_WAIT_SECONDS * 0.8
    assert elapsed < camera_stereo.CAMERA_SERVICE_FRAME_WAIT_SECONDS + 0.5


def test_cached_frame_is_refreshed_with_one_non_blocking_drain():
    node = _idle_node()
    node.current_jpeg_bytes = b"\xff\xd8stale\xff\xd9"
    node.queue = MagicMock()
    node.queue.tryGet.return_value = _jpeg_packet()

    response = types.SimpleNamespace(image_base64="")
    out = node.get_camera_image_callback(None, response)

    assert base64.b64decode(out.image_base64) == FAKE_JPEG
    assert node.queue.tryGet.call_count == 1


def test_cached_frame_without_a_new_packet_answers_from_the_cache():
    node = _idle_node()
    node.current_jpeg_bytes = b"\xff\xd8cached\xff\xd9"
    node.queue = MagicMock()
    node.queue.tryGet.return_value = None

    response = types.SimpleNamespace(image_base64="")
    out = node.get_camera_image_callback(None, response)

    assert base64.b64decode(out.image_base64) == b"\xff\xd8cached\xff\xd9"
    assert node.queue.tryGet.call_count == 1


def test_unavailable_camera_returns_empty_without_hanging():
    """``queue is None`` (PIB_CAMERA_STEREO=off / no device) must stay instant."""
    node = _idle_node()
    node.queue = None

    response = types.SimpleNamespace(image_base64="")
    started = time.monotonic()
    out = node.get_camera_image_callback(None, response)
    elapsed = time.monotonic() - started

    assert out.image_base64 == ""
    assert elapsed < 0.1
    assert node._last_camera_service_monotonic > 0.0


def test_service_callback_records_the_snapshot_grace_timestamp():
    node = _idle_node()
    node.queue = None
    before = time.monotonic()

    node.get_camera_image_callback(None, types.SimpleNamespace(image_base64=""))

    assert node._last_camera_service_monotonic >= before
    # The recorded timestamp re-arms PR-2306's snapshot grace window.
    assert node._camera_has_active_consumers(time.monotonic()) is True


def test_capture_color_frame_keeps_the_idle_frame_timestamp():
    node = _idle_node()
    node.queue = MagicMock()
    node.queue.tryGet.return_value = _jpeg_packet()

    assert node._capture_color_frame(42.0) is True
    assert node._last_idle_frame_monotonic == 42.0
    assert node.current_jpeg_bytes == FAKE_JPEG


def test_capture_color_frame_is_a_noop_without_a_queue():
    node = _idle_node()
    node.queue = None

    assert node._capture_color_frame(42.0) is False
    assert node.current_jpeg_bytes == b""
