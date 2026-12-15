"""Device-free tests for the folder gallery and the ArcFace face-crop chain.

The gallery is enrolled on the OAK only while the device is free, so every
device-facing path here is replaced by an injected embedder: the tests must run
without hardware, and they must prove that a cached gallery never touches the
device at all.
"""

import sys
import tempfile
import types
from pathlib import Path
import unittest
from unittest.mock import MagicMock, patch

import cv2
import numpy as np
import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))


# The camera node is a ROS node: importing it pulls rclpy, std_msgs and the
# generated datatypes messages. None of them exist in a plain test environment,
# so the minimum the import needs is stubbed before anything else is imported.
def _install_ros_stubs():
    def ensure(name):
        module = sys.modules.get(name)
        if module is not None:
            return module
        module = types.ModuleType(name)
        module.__created_by_face_recognition_tests__ = True
        sys.modules[name] = module
        return module

    rclpy = ensure("rclpy")
    rclpy.init = MagicMock()
    rclpy.shutdown = MagicMock()
    rclpy.spin = MagicMock()
    rclpy_node = ensure("rclpy.node")

    class _FakeNode:
        def __init__(self, *args, **kwargs):
            self._logger = MagicMock()

        def create_publisher(self, *args, **kwargs):
            return MagicMock()

        def create_subscription(self, *args, **kwargs):
            return MagicMock()

        def create_service(self, *args, **kwargs):
            return MagicMock()

        def create_timer(self, *args, **kwargs):
            return MagicMock()

        def get_logger(self):
            return self._logger

        def destroy_node(self):
            pass

    rclpy_node.Node = _FakeNode
    rclpy.node = rclpy_node

    def _message_class():
        class _Message:
            def __init__(self):
                self.data = None

        return _Message

    std_msgs = ensure("std_msgs")
    std_msgs_msg = ensure("std_msgs.msg")
    for name in ("Float32MultiArray", "Float64", "Int32", "Int32MultiArray", "String"):
        setattr(std_msgs_msg, name, _message_class())
    std_msgs.msg = std_msgs_msg

    sensor_msgs = ensure("sensor_msgs")
    sensor_msgs_msg = ensure("sensor_msgs.msg")

    class _CompressedImage:
        def __init__(self):
            self.header = types.SimpleNamespace(
                frame_id="", stamp=types.SimpleNamespace(sec=0, nanosec=0)
            )
            self.format = ""
            self.data = []

    class _Imu:
        def __init__(self):
            vector = lambda: types.SimpleNamespace(x=0.0, y=0.0, z=0.0)  # noqa: E731
            self.header = types.SimpleNamespace(
                frame_id="", stamp=types.SimpleNamespace(sec=0, nanosec=0)
            )
            self.linear_acceleration = vector()
            self.angular_velocity = vector()
            self.orientation = types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0)
            self.orientation_covariance = [0.0] * 9
            self.angular_velocity_covariance = [0.0] * 9
            self.linear_acceleration_covariance = [0.0] * 9

    sensor_msgs_msg.CompressedImage = _CompressedImage
    sensor_msgs_msg.Imu = _Imu
    sensor_msgs.msg = sensor_msgs_msg

    datatypes = ensure("datatypes")
    datatypes_msg = ensure("datatypes.msg")
    datatypes_srv = ensure("datatypes.srv")
    datatypes.msg = datatypes_msg
    datatypes.srv = datatypes_srv

    class _DummySrv:
        class Request:
            pass

        class Response:
            pass

    for name in (
        "GetCameraImage",
        "GetDepthFrame",
        "GetDistanceAtPx",
        "GetDetections",
        "ListModels",
        "StartModel",
        "StopModel",
    ):
        setattr(datatypes_srv, name, _DummySrv)

    class _DummyMsg:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None)
            self.detections = []

    for name in (
        "Detection",
        "DetectionArray",
        "ModelInfo",
        "ModelStatus",
        "ModelStatusArray",
    ):
        setattr(datatypes_msg, name, _DummyMsg)


_install_ros_stubs()

from ros_packages.camera.oak_d_lite import face_gallery as gallery_module
from ros_packages.camera.oak_d_lite import stereo as camera_stereo
from ros_packages.camera.oak_d_lite.face_crop import (
    FACE_CROP_TRANSLATORS,
    FACE_RECOGNITION_MODEL_ID,
    FACE_RECOGNITION_OUTPUT_LAYER,
    arcface_embedding,
    face_crop_classifier_id,
    is_face_crop_composite,
    translate_face_recognition,
)
from ros_packages.camera.oak_d_lite.face_gallery import (
    CACHE_REL_PATH,
    DEFAULT_RECOGNITION_THRESHOLD,
    EMBEDDING_DIM,
    MAX_PHOTOS_PER_PERSON,
    UNKNOWN_LABEL,
    FaceGallery,
    discover_gallery_images,
    enroll_gallery_images,
    gallery_fingerprint,
    gallery_from_embeddings,
    load_or_enroll_gallery,
    read_faces_dir,
    read_recognition_threshold,
)
from ros_packages.camera.oak_d_lite.model_registry import ModelRegistry
from ros_packages.camera.oak_d_lite.pipeline_manager import PipelineManager
from ros_packages.camera.oak_d_lite.stereo import CameraNode

FACE_DETECTOR_MODEL_ID = "face_detection_yunet_160x120"
RECOGNITION_COMPOSITE_ID = "face_recognition_crop"


def _manifest():
    return yaml.safe_load(
        (REPO_ROOT / "models" / "manifest.yaml").read_text(encoding="utf-8")
    )


def _manifest_by_id():
    return {entry["model_id"]: entry for entry in _manifest()["models"]}


def _basis_vector(index):
    vector = np.zeros(EMBEDDING_DIM, dtype=np.float32)
    vector[index] = 1.0
    return vector


def _logger():
    logger = MagicMock()
    logger.warning = MagicMock()
    logger.info = MagicMock()
    return logger


def _photo(path, colour=(10, 20, 30)):
    path.parent.mkdir(parents=True, exist_ok=True)
    image = np.full((64, 48, 3), colour, dtype=np.uint8)
    assert cv2.imwrite(str(path), image)
    return path


def _write_gallery(root, people):
    for person_id, count in people.items():
        for index in range(count):
            _photo(Path(root) / person_id / f"{index}.jpg")


class TestManifestComposite(unittest.TestCase):
    """The chain is a selectable composite; the raw embedding blob is not."""

    def test_raw_arcface_stays_non_selectable(self):
        entry = _manifest_by_id()["face-recognition-arcface-112x112"]
        self.assertFalse(entry["selectable"])
        self.assertEqual(entry["task"], "face_recognition")
        self.assertNotIn("composite", entry)

    def test_composite_names_the_detector_and_the_embedder(self):
        entry = _manifest_by_id()[RECOGNITION_COMPOSITE_ID]
        self.assertEqual(entry["task"], "face_recognition")
        self.assertTrue(entry["composite"])
        self.assertTrue(entry["selectable"])
        self.assertEqual(
            entry["artifacts"],
            [FACE_DETECTOR_MODEL_ID, "face-recognition-arcface-112x112"],
        )
        self.assertEqual(entry["publish_topic"], "detections/face_recognition_crop")

    def test_registry_computes_the_shave_budget_from_the_artifacts(self):
        by_id = _manifest_by_id()
        with tempfile.TemporaryDirectory() as store:
            store_path = Path(store)
            for model_id in (
                FACE_DETECTOR_MODEL_ID,
                "face-recognition-arcface-112x112",
            ):
                entry = by_id[model_id]
                blob = store_path / entry["file"]
                blob.parent.mkdir(parents=True, exist_ok=True)
                blob.write_bytes(b"\0" * int(entry["size_bytes"]))
            (store_path / "manifest.yaml").write_text(
                yaml.safe_dump(_manifest()), encoding="utf-8"
            )

            registry = ModelRegistry(store_path)
            record = registry.get(RECOGNITION_COMPOSITE_ID)
            self.assertIsNotNone(record)
            self.assertTrue(record.available)
            self.assertTrue(record.composite)
            self.assertTrue(record.selectable)
            self.assertEqual(
                record.artifact_ids,
                (FACE_DETECTOR_MODEL_ID, "face-recognition-arcface-112x112"),
            )
            # 4 SHVEs for YuNet and 4 for ArcFace, summed by the registry.
            self.assertEqual(record.shaves, 8)
            self.assertIsNotNone(registry.get("face-recognition-arcface-112x112"))


class TestFaceCropExclusivity(unittest.TestCase):
    """Face recognition and emotion share the one device side YuNet crop."""

    @staticmethod
    def _registry():
        records = []
        for model_id, classifier_id in (
            (RECOGNITION_COMPOSITE_ID, FACE_RECOGNITION_MODEL_ID),
            ("emotion_recognition_crop", "emotion_recognition_lfw_64x64"),
        ):
            records.append(
                types.SimpleNamespace(
                    model_id=model_id,
                    shaves=8,
                    available=True,
                    unavailable_reason="",
                    composite=True,
                    artifact_ids=(FACE_DETECTOR_MODEL_ID, classifier_id),
                    selectable=True,
                    publish_topic=f"detections/{model_id}",
                )
            )
        by_id = {record.model_id: record for record in records}
        return types.SimpleNamespace(
            get=lambda model_id: by_id.get(model_id),
            models=lambda: list(by_id.values()),
            selectable_models=lambda: list(by_id.values()),
        )

    def test_recognition_is_a_face_crop_composite_owned_by_one_chain(self):
        entry = _manifest_by_id()[RECOGNITION_COMPOSITE_ID]
        model = types.SimpleNamespace(
            composite=True, artifact_ids=tuple(entry["artifacts"])
        )
        self.assertTrue(is_face_crop_composite(model))
        self.assertEqual(
            face_crop_classifier_id(model.artifact_ids), FACE_RECOGNITION_MODEL_ID
        )
        self.assertIs(
            FACE_CROP_TRANSLATORS[FACE_RECOGNITION_MODEL_ID],
            translate_face_recognition,
        )

    def test_second_face_crop_is_refused_while_recognition_runs(self):
        rebuild = MagicMock(return_value=True)
        manager = PipelineManager(
            self._registry(),
            rebuild,
            lambda timeout: True,
            lambda: True,
            sleep=lambda delay: None,
        )

        self.assertTrue(manager.start(RECOGNITION_COMPOSITE_ID, 0, "ui")[0])
        rebuild.reset_mock()

        success, message = manager.start("emotion_recognition_crop", 0, "ui")

        self.assertFalse(success)
        self.assertEqual(
            message,
            "Model emotion_recognition_crop conflicts with the active "
            "face_recognition_crop: only one face-crop composite may run at a time",
        )
        rebuild.assert_not_called()


class TestGalleryDiscovery(unittest.TestCase):
    def test_immediate_non_hidden_directories_are_people(self):
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 2, "bob": 1})
            (Path(root) / ".hidden").mkdir()
            _photo(Path(root) / ".hidden" / "x.jpg")
            _photo(Path(root) / "alice" / ".draft.jpg")
            (Path(root) / "alice" / "notes.txt").write_text("x", encoding="utf-8")
            (Path(root) / "loose.jpg").parent.mkdir(exist_ok=True)
            _photo(Path(root) / "loose.jpg")

            images = discover_gallery_images(root)

        self.assertEqual(
            [(person, path.name) for person, path in images],
            [("alice", "0.jpg"), ("alice", "1.jpg"), ("bob", "0.jpg")],
        )
        self.assertTrue(all(path.is_absolute() for _, path in images))

    def test_missing_and_empty_directories_are_tolerated(self):
        with tempfile.TemporaryDirectory() as root:
            self.assertEqual(discover_gallery_images(Path(root) / "absent"), [])
            self.assertEqual(discover_gallery_images(root), [])

    def test_person_and_photo_caps_truncate_with_a_warning(self):
        logger = _logger()
        monkeypatch = pytest.MonkeyPatch()
        try:
            monkeypatch.setattr(gallery_module, "MAX_GALLERY_PERSONS", 2)
            monkeypatch.setattr(gallery_module, "MAX_PHOTOS_PER_PERSON", 2)
            with tempfile.TemporaryDirectory() as root:
                _write_gallery(root, {"alice": 4, "bob": 1, "carol": 1})
                images = discover_gallery_images(root, logger=logger)
        finally:
            monkeypatch.undo()

        # Two of three person folders, and two of alice's four photos.
        self.assertEqual(
            [(person, path.name) for person, path in images],
            [("alice", "0.jpg"), ("alice", "1.jpg"), ("bob", "0.jpg")],
        )
        self.assertEqual(logger.warning.call_count, 2)

    def test_caps_are_generous_enough_for_a_household(self):
        self.assertGreaterEqual(gallery_module.MAX_GALLERY_PERSONS, 10)
        self.assertGreaterEqual(MAX_PHOTOS_PER_PERSON, 5)


class TestGalleryFingerprintAndCache(unittest.TestCase):
    def test_fingerprint_is_stable_until_size_time_or_blob_changes(self):
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 1})
            images = discover_gallery_images(root)
            first = gallery_fingerprint(root, images, "blob-a")
            self.assertEqual(first, gallery_fingerprint(root, images, "blob-a"))
            self.assertNotEqual(first, gallery_fingerprint(root, images, "blob-b"))

            photo = images[0][1]
            photo.write_bytes(photo.read_bytes() + b"more")
            self.assertNotEqual(first, gallery_fingerprint(root, images, "blob-a"))

    def test_cache_round_trip_is_atomic_and_leaves_no_temporary_file(self):
        with tempfile.TemporaryDirectory() as root:
            cache_path = Path(root) / CACHE_REL_PATH
            gallery = gallery_from_embeddings(
                [("alice", _basis_vector(0)), ("bob", _basis_vector(1))]
            )

            gallery.save_cache(cache_path, "fingerprint")

            self.assertTrue(cache_path.is_file())
            self.assertEqual(
                sorted(path.name for path in cache_path.parent.iterdir()),
                [cache_path.name],
            )
            restored = FaceGallery.load_cache(cache_path, "fingerprint")
            self.assertIsNotNone(restored)
            self.assertEqual(restored.labels, ("alice", "bob"))
            self.assertEqual(restored.person_count, 2)
            self.assertEqual(restored.matrix.shape, (2, EMBEDDING_DIM))

    def test_cache_is_rejected_for_another_fingerprint_or_corruption(self):
        with tempfile.TemporaryDirectory() as root:
            cache_path = Path(root) / CACHE_REL_PATH
            gallery_from_embeddings([("alice", _basis_vector(0))]).save_cache(
                cache_path, "fingerprint"
            )
            self.assertIsNone(FaceGallery.load_cache(cache_path, "other"))
            self.assertIsNone(FaceGallery.load_cache(cache_path, ""))

            cache_path.write_bytes(b"not an npz file")
            self.assertIsNone(FaceGallery.load_cache(cache_path, "fingerprint"))
            self.assertIsNone(
                FaceGallery.load_cache(Path(root) / "absent.npz", "fingerprint")
            )


class TestGalleryMatch(unittest.TestCase):
    def test_top_photo_per_person_decides_and_margin_names_the_runner_up(self):
        gallery = gallery_from_embeddings(
            [
                ("alice", _basis_vector(0)),
                ("alice", (_basis_vector(0) + _basis_vector(1)) / np.sqrt(2)),
                ("bob", _basis_vector(2)),
            ]
        )

        label, score, margin = gallery.match(_basis_vector(0))

        self.assertEqual(label, "alice")
        self.assertAlmostEqual(score, 1.0, places=5)
        self.assertAlmostEqual(margin, 1.0, places=5)
        self.assertEqual(gallery.person_count, 2)

    def test_threshold_boundary_separates_a_match_from_an_unknown(self):
        gallery = gallery_from_embeddings([("alice", _basis_vector(0))])
        query = 0.5 * _basis_vector(0) + np.sqrt(1.0 - 0.25) * _basis_vector(1)

        matched_label, matched_score, _ = gallery.match(query, threshold=0.49)
        unknown_label, unknown_score, _ = gallery.match(query, threshold=0.51)

        self.assertEqual(matched_label, "alice")
        self.assertAlmostEqual(matched_score, 0.5, places=5)
        self.assertEqual(unknown_label, UNKNOWN_LABEL)
        self.assertTrue(0.0 <= unknown_score <= 1.0)

    def test_single_person_gallery_reports_its_own_score_as_the_margin(self):
        gallery = gallery_from_embeddings([("alice", _basis_vector(0))])
        query = 0.25 * _basis_vector(0) + np.sqrt(1.0 - 0.0625) * _basis_vector(1)

        label, score, margin = gallery.match(query, threshold=0.1)

        self.assertEqual(label, "alice")
        self.assertAlmostEqual(score, 0.25, places=5)
        self.assertAlmostEqual(margin, score, places=5)

    def test_empty_gallery_never_names_anybody(self):
        empty = FaceGallery()
        self.assertTrue(empty.is_empty)
        self.assertEqual(empty.match(_basis_vector(0)), (UNKNOWN_LABEL, 0.0, 0.0))

    def test_degenerate_and_malformed_embeddings_do_not_match(self):
        gallery = gallery_from_embeddings([("alice", _basis_vector(0))])
        self.assertEqual(
            gallery.match(np.zeros(EMBEDDING_DIM)), (UNKNOWN_LABEL, 0.0, 0.0)
        )
        with self.assertRaises(ValueError):
            gallery.match(np.zeros(EMBEDDING_DIM - 1))


class TestEmbeddingGuards(unittest.TestCase):
    def test_embedding_is_l2_normalised_float32(self):
        packet = types.SimpleNamespace(
            getTensor=lambda name: np.full(EMBEDDING_DIM, 3.0, dtype=np.float16)
        )
        embedding = arcface_embedding(packet)
        self.assertEqual(embedding.dtype, np.float32)
        self.assertEqual(embedding.shape, (EMBEDDING_DIM,))
        self.assertAlmostEqual(float(np.linalg.norm(embedding)), 1.0, places=5)

    def test_single_exported_layer_is_used_when_the_name_differs(self):
        packet = types.SimpleNamespace(
            getAllLayerNames=lambda: ["pre_fc1/alternative"],
            getTensor=lambda name: np.ones(EMBEDDING_DIM, dtype=np.float32),
        )
        self.assertEqual(arcface_embedding(packet).shape, (EMBEDDING_DIM,))

    def test_missing_named_layer_with_several_layers_fails_loudly(self):
        packet = types.SimpleNamespace(
            getAllLayerNames=lambda: ["a", "b"],
            getTensor=lambda name: np.ones(EMBEDDING_DIM, dtype=np.float32),
        )
        with self.assertRaises(ValueError):
            arcface_embedding(packet)

        named = types.SimpleNamespace(
            getAllLayerNames=lambda: [FACE_RECOGNITION_OUTPUT_LAYER, "extra"],
            getTensor=lambda name: (_ for _ in ()).throw(KeyError(name)),
        )
        with self.assertRaises(ValueError):
            arcface_embedding(named)

    def test_wrong_length_non_finite_and_directionless_embeddings_are_refused(self):
        with self.assertRaises(ValueError):
            arcface_embedding(types.SimpleNamespace(getTensor=lambda name: np.ones(64)))
        with self.assertRaises(ValueError):
            arcface_embedding(
                types.SimpleNamespace(
                    getTensor=lambda name: np.full(EMBEDDING_DIM, np.nan)
                )
            )
        with self.assertRaises(ValueError):
            arcface_embedding(
                types.SimpleNamespace(getTensor=lambda name: np.zeros(EMBEDDING_DIM))
            )


def _face():
    box = types.SimpleNamespace(
        center=types.SimpleNamespace(x=0.5, y=0.4),
        size=types.SimpleNamespace(width=0.2, height=0.4),
        angle=0.0,
    )
    return types.SimpleNamespace(getBoundingBox=lambda: box)


@pytest.fixture
def detection_message(monkeypatch):
    class Detection:
        pass

    datatypes = types.ModuleType("datatypes")
    datatypes_msg = types.ModuleType("datatypes.msg")
    datatypes_msg.Detection = Detection
    datatypes.msg = datatypes_msg
    monkeypatch.setitem(sys.modules, "datatypes", datatypes)
    monkeypatch.setitem(sys.modules, "datatypes.msg", datatypes_msg)
    return Detection


def test_translation_publishes_the_matched_person_score_and_margin(
    detection_message,
):
    gallery = gallery_from_embeddings(
        [("alice", _basis_vector(0)), ("bob", _basis_vector(1))]
    )
    packet = types.SimpleNamespace(
        getTensor=lambda name: _basis_vector(0).astype(np.float16)
    )

    detection = translate_face_recognition(
        packet, _face(), 1280, 720, gallery=gallery, threshold=0.4
    )

    assert detection.label == "alice"
    assert detection.score == pytest.approx(1.0, abs=1e-5)
    assert (detection.x_min, detection.y_min) == (512, 144)
    assert (detection.x_max, detection.y_max) == (768, 432)
    assert detection.scalar_names == ["margin", "gallery_persons"]
    assert detection.scalar_values == pytest.approx([1.0, 2.0])
    assert detection.keypoint_names == []


def test_translation_without_a_gallery_reports_unknown(detection_message):
    packet = types.SimpleNamespace(
        getTensor=lambda name: np.ones(EMBEDDING_DIM, dtype=np.float32)
    )

    for gallery in (None, FaceGallery()):
        detection = translate_face_recognition(packet, _face(), 1280, 720, gallery)
        assert detection.label == UNKNOWN_LABEL
        assert detection.score == 0.0
        assert detection.scalar_values == pytest.approx([0.0, 0.0])


def test_translation_keeps_a_distance_from_the_threshold(detection_message):
    gallery = gallery_from_embeddings([("alice", _basis_vector(0))])
    query = 0.2 * _basis_vector(0) + np.sqrt(1.0 - 0.04) * _basis_vector(1)
    packet = types.SimpleNamespace(getTensor=lambda name: query.astype(np.float32))

    detection = translate_face_recognition(
        packet, _face(), 1280, 720, gallery=gallery, threshold=0.4
    )

    assert detection.label == UNKNOWN_LABEL
    assert detection.score == pytest.approx(0.2, abs=1e-5)


class TestEnrollment(unittest.TestCase):
    def test_unreadable_and_faceless_photos_are_skipped_with_a_warning(self):
        logger = _logger()
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            broken = root_path / "alice" / "broken.jpg"
            broken.parent.mkdir(parents=True)
            broken.write_bytes(b"not an image")
            blank = _photo(root_path / "alice" / "blank.jpg", colour=(0, 0, 0))
            _photo(root_path / "alice" / "good.jpg", colour=(50, 50, 50))
            images = discover_gallery_images(root_path)
            self.assertEqual(len(images), 3)
            # Sorted, so the faceless photo is the first one enrolled.
            self.assertEqual([path for _, path in images][0], blank)

            def embed_image(image):
                # The black photo stands in for a frame without a detectable face.
                return None if float(image.mean()) < 20.0 else _basis_vector(0)

            embedded = enroll_gallery_images(images, lambda image: None, logger)
            self.assertEqual(embedded, [])
            self.assertEqual(logger.warning.call_count, len(images))

            enrolled = enroll_gallery_images(images, embed_image, logger=logger)

        # One unreadable and one faceless photo are dropped, the third survives.
        self.assertEqual([person for person, _ in enrolled], ["alice"])
        self.assertEqual(logger.warning.call_count, len(images) + 2)

    def test_embedding_errors_skip_only_that_photo(self):
        logger = _logger()
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 2})
            images = discover_gallery_images(root)
            calls = []

            def embed_image(image):
                calls.append(1)
                if len(calls) == 1:
                    raise ValueError("face embedding has no direction")
                return _basis_vector(0)

            enrolled = enroll_gallery_images(images, embed_image, logger=logger)

        self.assertEqual(len(enrolled), 1)
        self.assertEqual(logger.warning.call_count, 1)

    def test_a_dead_device_aborts_the_whole_enrollment(self):
        """A device that stops answering is not one bad photo after another."""
        logger = _logger()
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 3})

            def embedder(images, _yunet, _arcface, logger=None):
                def embed_image(image):
                    raise RuntimeError("the OAK did not answer the face detector")

                return enroll_gallery_images(images, embed_image, logger)

            gallery = load_or_enroll_gallery(
                root,
                "/yunet.blob",
                "/arcface.blob",
                embedder=embedder,
                logger=logger,
            )

        self.assertTrue(gallery.is_empty)
        self.assertEqual(logger.warning.call_count, 1)


class TestLoadOrEnroll(unittest.TestCase):
    def test_cache_hit_does_not_call_the_embedder_or_the_device(self):
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 2, "bob": 1})
            first = load_or_enroll_gallery(
                root,
                "/yunet.blob",
                "/arcface.blob",
                blob_sha256="blob",
                embedder=lambda images, _y, _a, logger=None: [
                    ("alice", _basis_vector(0)),
                    ("bob", _basis_vector(1)),
                ],
            )
            self.assertEqual(first.person_count, 2)

            def must_not_run(*_args, **_kwargs):
                raise AssertionError("enrollment must not run on a cache hit")

            second = load_or_enroll_gallery(
                root,
                "/yunet.blob",
                "/arcface.blob",
                blob_sha256="blob",
                embedder=must_not_run,
            )

        self.assertEqual(second.labels, first.labels)
        np.testing.assert_allclose(second.matrix, first.matrix)

    def test_new_photo_or_new_blob_re_enrolls_and_rewrites_the_cache(self):
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 1})
            calls = []

            def embedder(images, _yunet, _arcface, logger=None):
                calls.append(len(images))
                return [("alice", _basis_vector(0))]

            load_or_enroll_gallery(
                root,
                "/yunet.blob",
                "/arcface.blob",
                blob_sha256="v1",
                embedder=embedder,
            )
            load_or_enroll_gallery(
                root,
                "/yunet.blob",
                "/arcface.blob",
                blob_sha256="v2",
                embedder=embedder,
            )
            _write_gallery(root, {"alice": 2})
            load_or_enroll_gallery(
                root,
                "/yunet.blob",
                "/arcface.blob",
                blob_sha256="v2",
                embedder=embedder,
            )

        self.assertEqual(calls, [1, 1, 2])

    def test_empty_or_missing_faces_dir_enrolls_nothing(self):
        with tempfile.TemporaryDirectory() as root:
            gallery = load_or_enroll_gallery(
                Path(root) / "absent",
                "/yunet.blob",
                "/arcface.blob",
                embedder=lambda *_args, **_kwargs: (_ for _ in ()).throw(
                    AssertionError("no images means no enrollment")
                ),
            )
        self.assertTrue(gallery.is_empty)
        self.assertEqual(gallery.person_count, 0)

    def test_enrollment_failure_degrades_to_an_empty_gallery(self):
        logger = _logger()
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 1})

            def embedder(*_args, **_kwargs):
                raise RuntimeError("No available devices")

            gallery = load_or_enroll_gallery(
                root, "/yunet.blob", "/arcface.blob", embedder=embedder, logger=logger
            )
            cache_path = Path(root) / CACHE_REL_PATH

        self.assertTrue(gallery.is_empty)
        self.assertEqual(logger.warning.call_count, 1)
        self.assertFalse(cache_path.exists())

    def test_read_only_faces_dir_still_returns_the_gallery(self):
        logger = _logger()
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 1})
            cache_path = Path(root) / CACHE_REL_PATH
            blocker = cache_path.parent
            blocker.mkdir(parents=True)
            blocker.chmod(0o500)
            try:
                gallery = load_or_enroll_gallery(
                    root,
                    "/yunet.blob",
                    "/arcface.blob",
                    embedder=lambda *_a, **_k: [("alice", _basis_vector(0))],
                    logger=logger,
                )
            finally:
                blocker.chmod(0o700)

        self.assertEqual(gallery.labels, ("alice",))
        self.assertEqual(logger.warning.call_count, 1)

    def test_no_faces_detected_skips_the_photo(self):
        logger = _logger()
        with tempfile.TemporaryDirectory() as root:
            _write_gallery(root, {"alice": 1})

            def embedder(images, _yunet, _arcface, logger=None):
                return enroll_gallery_images(images, lambda image: None, logger)

            gallery = load_or_enroll_gallery(
                root,
                "/yunet.blob",
                "/arcface.blob",
                embedder=embedder,
                logger=logger,
            )

        self.assertTrue(gallery.is_empty)
        logger.warning.assert_called_once()

    def test_oak_enrollment_releases_the_device_before_the_camera_starts(self):
        order = []

        class _Pipeline:
            def __enter__(self):
                order.append("enter")
                return self

            def __exit__(self, *_exc):
                order.append("exit")
                return False

        session = MagicMock()
        session.start.side_effect = lambda: order.append("start")
        session.stop.side_effect = lambda: order.append("stop")

        with (
            patch.object(gallery_module.dai, "Pipeline", _Pipeline),
            patch.object(
                gallery_module, "create_yunet_archive", return_value="archive"
            ),
            patch.object(gallery_module, "_OakEmbeddingSession", return_value=session),
        ):
            gallery_module.enroll_gallery_on_oak([], "/yunet.blob", "/arcface.blob")

        # Stop happens inside the context, so the device is free before the live
        # pipeline is built and long before the process ends.
        self.assertEqual(order, ["enter", "start", "stop", "exit"])
        session.start.assert_called_once_with()


def test_environment_defaults_and_threshold_parsing():
    monkeypatch = pytest.MonkeyPatch()
    try:
        monkeypatch.delenv("PIB_FACES_DIR", raising=False)
        monkeypatch.delenv("PIB_FACE_RECOGNITION_THRESHOLD", raising=False)
        assert read_faces_dir() == "/data/faces"
        assert read_recognition_threshold() == DEFAULT_RECOGNITION_THRESHOLD

        monkeypatch.setenv("PIB_FACES_DIR", "/srv/faces")
        assert read_faces_dir() == "/srv/faces"

        logger = _logger()
        monkeypatch.setenv("PIB_FACE_RECOGNITION_THRESHOLD", "0.55")
        assert read_recognition_threshold(logger) == pytest.approx(0.55)
        # Out-of-range values are clamped, and garbage falls back to the default.
        monkeypatch.setenv("PIB_FACE_RECOGNITION_THRESHOLD", "1.7")
        assert read_recognition_threshold(logger) == pytest.approx(1.0)
        monkeypatch.setenv("PIB_FACE_RECOGNITION_THRESHOLD", "-0.2")
        assert read_recognition_threshold(logger) == pytest.approx(0.0)
        monkeypatch.setenv("PIB_FACE_RECOGNITION_THRESHOLD", "not a number")
        assert read_recognition_threshold(logger) == DEFAULT_RECOGNITION_THRESHOLD
        assert logger.warning.call_count == 3
    finally:
        monkeypatch.undo()


class TestGalleryBeforeTheDeviceIsClaimed(unittest.TestCase):
    """Enrollment needs the device free, so it must run before dai.Pipeline()."""

    @staticmethod
    def _recognition_model():
        return types.SimpleNamespace(
            model_id=RECOGNITION_COMPOSITE_ID,
            composite=True,
            artifact_ids=(FACE_DETECTOR_MODEL_ID, FACE_RECOGNITION_MODEL_ID),
            selectable=True,
            shaves=8,
            publish_topic="detections/face_recognition_crop",
            available=True,
            unavailable_reason="",
        )

    def _node(self):
        with patch.object(CameraNode, "__init__", lambda self: None):
            node = CameraNode()
        node.get_logger = MagicMock()
        return node

    def test_gallery_is_prepared_before_the_pipeline_claims_the_device(self):
        node = self._node()
        node._pipeline_models = [types.SimpleNamespace(model=self._recognition_model())]
        order = []
        node._prepare_face_gallery = MagicMock(
            side_effect=lambda: order.append("gallery")
        )

        with (
            patch("ros_packages.camera.oak_d_lite.stereo.dai") as mock_dai,
            patch(
                "ros_packages.camera.oak_d_lite.stereo.create_archive",
                return_value=_fake_archive(),
            ),
        ):
            mock_dai.Pipeline.side_effect = lambda *args, **kwargs: (
                order.append("pipeline"),
                MagicMock(),
            )[1]
            node.model_registry = MagicMock()
            node.model_registry.get.side_effect = {
                FACE_DETECTOR_MODEL_ID: types.SimpleNamespace(
                    model_id=FACE_DETECTOR_MODEL_ID, blob_path="/yunet.blob"
                ),
                FACE_RECOGNITION_MODEL_ID: types.SimpleNamespace(
                    model_id=FACE_RECOGNITION_MODEL_ID,
                    blob_path="/arcface.blob",
                    input_width=112,
                    input_height=112,
                    shaves=4,
                ),
            }.get

            node._build_pipeline(include_stereo=False)

        node._prepare_face_gallery.assert_called_once_with()
        self.assertEqual(order[:2], ["gallery", "pipeline"])

    def test_gallery_is_not_prepared_for_other_models(self):
        node = self._node()
        node._pipeline_models = [
            types.SimpleNamespace(
                model=types.SimpleNamespace(
                    model_id="hand_tracking",
                    composite=True,
                    artifact_ids=("palm_detection_128x128",),
                )
            )
        ]
        node._prepare_face_gallery = MagicMock()
        node._build_hand_pipeline = MagicMock()

        with patch("ros_packages.camera.oak_d_lite.stereo.dai"):
            node._build_pipeline(include_stereo=False)

        node._prepare_face_gallery.assert_not_called()
        node._build_hand_pipeline.assert_called_once_with(
            node._pipeline_models[0].model
        )

    def test_face_crop_translator_binds_the_gallery_and_threshold(self):
        node = self._node()
        node.pipeline = MagicMock()
        node.camRgb = MagicMock()
        node.face_crop_model_id = None
        node.face_crop_translator = None
        node.model_registry = MagicMock()
        node.model_registry.get.side_effect = {
            FACE_DETECTOR_MODEL_ID: types.SimpleNamespace(
                model_id=FACE_DETECTOR_MODEL_ID, blob_path="/yunet.blob"
            ),
            FACE_RECOGNITION_MODEL_ID: types.SimpleNamespace(
                model_id=FACE_RECOGNITION_MODEL_ID,
                blob_path="/arcface.blob",
                input_width=112,
                input_height=112,
                shaves=4,
            ),
        }.get
        node._face_gallery = gallery_from_embeddings([("alice", _basis_vector(0))])
        node._face_recognition_threshold = 0.35

        with (
            patch("ros_packages.camera.oak_d_lite.stereo.dai"),
            patch(
                "ros_packages.camera.oak_d_lite.stereo.create_archive",
                return_value=_fake_archive(),
            ),
            patch(
                "ros_packages.camera.oak_d_lite.pipeline_builders_mixin.translate_face_recognition"
            ) as translate,
        ):
            node._build_face_crop_pipeline(
                types.SimpleNamespace(
                    model_id=RECOGNITION_COMPOSITE_ID,
                    artifact_ids=(
                        FACE_DETECTOR_MODEL_ID,
                        FACE_RECOGNITION_MODEL_ID,
                    ),
                )
            )
            node.face_crop_translator(types.SimpleNamespace(), _face(), 1280, 720)

        self.assertIs(node.face_crop_model_id, RECOGNITION_COMPOSITE_ID)
        kwargs = translate.call_args.kwargs
        self.assertIs(kwargs["gallery"], node._face_gallery)
        self.assertEqual(kwargs["threshold"], 0.35)
        self.assertEqual(translate.call_args.args[2:], (1280, 720))


def _fake_archive():
    archive = MagicMock()
    archive.getInputWidth.return_value = 160
    archive.getInputHeight.return_value = 120
    return archive


def test_prepare_face_gallery_enrolls_before_any_pipeline_is_created():
    """``_prepare_face_gallery`` itself must not touch the live pipeline."""
    with patch.object(CameraNode, "__init__", lambda self: None):
        node = CameraNode()
    node.get_logger = MagicMock()
    node.pipeline = None
    node.model_registry = MagicMock()
    node.model_registry.get.side_effect = {
        FACE_DETECTOR_MODEL_ID: types.SimpleNamespace(blob_path="/yunet.blob"),
        FACE_RECOGNITION_MODEL_ID: types.SimpleNamespace(blob_path="/arcface.blob"),
    }.get

    with (
        patch(
            "ros_packages.camera.oak_d_lite.pipeline_builders_mixin.load_or_enroll_gallery",
            return_value=FaceGallery(),
        ) as load,
        patch(
            "ros_packages.camera.oak_d_lite.pipeline_builders_mixin.file_sha256",
            return_value="sha",
        ),
        patch(
            "ros_packages.camera.oak_d_lite.pipeline_builders_mixin.read_faces_dir",
            return_value="/data/faces",
        ),
        patch(
            "ros_packages.camera.oak_d_lite.pipeline_builders_mixin.read_recognition_threshold",
            return_value=0.4,
        ),
    ):
        gallery = node._prepare_face_gallery()

    assert gallery.is_empty
    assert node._face_recognition_threshold == 0.4
    assert node.pipeline is None
    load.assert_called_once()
    assert load.call_args.args == ("/data/faces", "/yunet.blob", "/arcface.blob")
    assert load.call_args.kwargs["blob_sha256"] == "sha"
    node.get_logger().warning.assert_called_once()


def test_compose_mounts_the_face_gallery_and_sets_the_threshold():
    compose = (REPO_ROOT / "docker-compose.yaml").read_text(encoding="utf-8")
    camera_section = compose.split("  ros-camera:", 1)[1].split("\n  ros-", 1)[0]
    assert "${PIB_FACES_DIR:-/home/pib/app/pib-faces}:/data/faces" in camera_section
    assert "PIB_FACES_DIR=/data/faces" in camera_section
    assert (
        "PIB_FACE_RECOGNITION_THRESHOLD=${PIB_FACE_RECOGNITION_THRESHOLD:-0.40}"
        in camera_section
    )


def test_camera_module_constants_match_the_enrollment_crop():
    """The device crop and the enrollment crop must stay identical."""
    from ros_packages.camera.oak_d_lite.face_crop import FACE_CROP_PADDING

    assert gallery_module.ENROLLMENT_CROP_PADDING == FACE_CROP_PADDING
    assert gallery_module.DETECTOR_INPUT_SIZE == (160, 120)
    assert gallery_module.EMBEDDING_INPUT_SIZE == (112, 112)
    assert camera_stereo.FACE_CROP_SOURCE_WIDTH == 1152
