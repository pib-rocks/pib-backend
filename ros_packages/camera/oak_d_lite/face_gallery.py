"""Folder-backed face gallery for the OAK ArcFace face-recognition chain.

A gallery is a directory of one folder per person, each holding a handful of
photos. Every photo is embedded once with the ArcFace network while the OAK
device is still free; the embeddings are cached next to the photos so later
pipeline builds match directly against the cache and never touch the device
before the live pipeline claims it.
"""

import datetime
import hashlib
import math
import os
from pathlib import Path
import tempfile
import time
import zipfile

import cv2
import depthai as dai
from depthai_nodes.node import ParsingNeuralNetwork
import numpy as np

from .task_archives import create_yunet_archive

DEFAULT_FACES_DIR = "/data/faces"
DEFAULT_RECOGNITION_THRESHOLD = 0.40
EMBEDDING_DIM = 128
SUPPORTED_IMAGE_EXTENSIONS = frozenset({".jpg", ".jpeg", ".png", ".webp"})
MAX_GALLERY_PERSONS = 50
MAX_PHOTOS_PER_PERSON = 20
CACHE_REL_PATH = ".cache/embeddings_cache.npz"
UNKNOWN_LABEL = "unknown"
# Bumping this invalidates every stored cache, so a change in how embeddings
# are produced cannot be served from an older cache.
CACHE_FORMAT_VERSION = "v1"
FACE_RECOGNITION_MODEL_ID = "face-recognition-arcface-112x112"
# The shipped blob exports exactly one tensor under this name.
FACE_RECOGNITION_OUTPUT_LAYER = "pre_fc1/Fused_Add_"
DETECTOR_INPUT_SIZE = (160, 120)
EMBEDDING_INPUT_SIZE = (112, 112)
# Must equal face_crop.FACE_CROP_PADDING: an enrolled crop has to look like the
# crops the live chain feeds the same network.
ENROLLMENT_CROP_PADDING = 0.1
ARCFACE_SHAVES = 4
# One host-fed frame has to come back in this window. A device that answers
# nothing is treated as unusable rather than keeping the camera start waiting
# once per gallery photo.
ENROLLMENT_TIMEOUT_SECONDS = 5.0


def _warn(logger, message):
    if logger is not None:
        logger.warning(message)


def file_sha256(path):
    """SHA-256 of a file, or an empty string when it cannot be read."""
    digest = hashlib.sha256()
    try:
        with Path(path).open("rb") as handle:
            for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(chunk)
    except OSError:
        return ""
    return digest.hexdigest()


def read_faces_dir():
    """Directory the gallery is read from, defaulting to the mounted path."""
    return os.environ.get("PIB_FACES_DIR", "").strip() or DEFAULT_FACES_DIR


def read_recognition_threshold(logger=None):
    """Cosine threshold from the environment, clamped to a usable range."""
    raw = os.environ.get("PIB_FACE_RECOGNITION_THRESHOLD", "").strip()
    if not raw:
        return DEFAULT_RECOGNITION_THRESHOLD
    try:
        value = float(raw)
        if not math.isfinite(value):
            raise ValueError
    except ValueError:
        _warn(
            logger,
            f"Invalid PIB_FACE_RECOGNITION_THRESHOLD={raw!r}; using "
            f"{DEFAULT_RECOGNITION_THRESHOLD:.2f}.",
        )
        return DEFAULT_RECOGNITION_THRESHOLD
    clamped = min(1.0, max(0.0, value))
    if clamped != value:
        _warn(
            logger,
            f"PIB_FACE_RECOGNITION_THRESHOLD={raw} is outside 0..1; using "
            f"{clamped:.2f}.",
        )
    return clamped


def discover_gallery_images(faces_dir, logger=None):
    """Return ``(person_id, path)`` for every usable gallery photo.

    Only immediate, non-hidden subdirectories are person folders. Hidden files,
    unsupported extensions and anything that is not a file are ignored. Both
    soft caps are enforced with a warning rather than by refusing the gallery:
    a huge folder must not keep the camera from starting.
    """
    root = Path(faces_dir)
    try:
        entries = sorted(root.iterdir())
    except OSError:
        return []

    person_dirs = [
        entry for entry in entries if entry.is_dir() and not entry.name.startswith(".")
    ]
    if len(person_dirs) > MAX_GALLERY_PERSONS:
        _warn(
            logger,
            f"Face gallery {root} holds {len(person_dirs)} person folders; "
            f"enrolling the first {MAX_GALLERY_PERSONS}.",
        )
        person_dirs = person_dirs[:MAX_GALLERY_PERSONS]

    images = []
    for person_dir in person_dirs:
        try:
            children = sorted(person_dir.iterdir())
        except OSError:
            continue
        photos = [
            child
            for child in children
            if not child.name.startswith(".")
            and child.suffix.lower() in SUPPORTED_IMAGE_EXTENSIONS
            and child.is_file()
        ]
        if len(photos) > MAX_PHOTOS_PER_PERSON:
            _warn(
                logger,
                f"Person folder {person_dir} holds {len(photos)} photos; "
                f"enrolling the first {MAX_PHOTOS_PER_PERSON}.",
            )
            photos = photos[:MAX_PHOTOS_PER_PERSON]
        images.extend((person_dir.name, photo) for photo in photos)
    return images


def gallery_fingerprint(faces_dir, images, blob_sha256=""):
    """Deterministic digest of everything an enrolled embedding depends on."""
    digest = hashlib.sha256()
    digest.update(CACHE_FORMAT_VERSION.encode("utf-8"))
    digest.update(b"\0")
    digest.update(str(blob_sha256).encode("utf-8"))
    root = Path(faces_dir)
    for person_id, path in images:
        try:
            relative = path.relative_to(root).as_posix()
        except ValueError:
            relative = f"{person_id}/{path.name}"
        try:
            stat = path.stat()
            key = f"{relative}:{stat.st_size}:{stat.st_mtime_ns}"
        except OSError:
            key = f"{relative}:missing"
        digest.update(b"\0")
        digest.update(key.encode("utf-8"))
    return digest.hexdigest()


def normalise_embedding(values):
    """Validate one embedding and return it as a unit float32 vector.

    ``None`` means the values are well-formed but carry no direction, which is
    treated as "cannot be compared" instead of an error.
    """
    data = np.asarray(values, dtype=np.float64).reshape(-1)
    if data.size != EMBEDDING_DIM:
        raise ValueError(
            f"face embedding has {data.size} values, expected {EMBEDDING_DIM}"
        )
    if not np.all(np.isfinite(data)):
        raise ValueError("face embedding contains a non-finite value")
    norm = float(np.linalg.norm(data))
    if not math.isfinite(norm) or norm <= 1e-12:
        return None
    return (data / norm).astype(np.float32)


def _normalised_rows(data):
    """Row-normalise an embedding matrix, leaving degenerate rows at zero."""
    norms = np.linalg.norm(data, axis=1, keepdims=True)
    safe = np.where(norms > 1e-12, norms, 1.0)
    return (data / safe).astype(np.float32)


class FaceGallery:
    """L2-normalised embeddings plus the person each row belongs to."""

    def __init__(self, person_names=(), labels=(), matrix=None):
        self.person_names = tuple(str(name) for name in person_names)
        self.labels = tuple(str(label) for label in labels)
        if matrix is None:
            self.matrix = np.zeros((0, EMBEDDING_DIM), dtype=np.float32)
        else:
            data = np.asarray(matrix, dtype=np.float32)
            if data.ndim != 2 or data.shape[1] != EMBEDDING_DIM:
                raise ValueError(
                    f"face gallery matrix must be (N, {EMBEDDING_DIM}), got "
                    f"{data.shape}"
                )
            self.matrix = _normalised_rows(data)
        if len(self.labels) != self.matrix.shape[0]:
            raise ValueError("face gallery labels must match its embedding rows")

    @property
    def is_empty(self):
        return self.matrix.shape[0] == 0

    @property
    def person_count(self):
        if self.person_names:
            return len(self.person_names)
        return len(set(self.labels))

    def match(self, embedding, threshold=DEFAULT_RECOGNITION_THRESHOLD):
        """Match one embedding, returning ``(label, score, margin)``.

        The score is the best cosine similarity of any enrolled photo of the
        winning person; the margin is how far it leads the runner-up person, so
        an ambiguous face can be told apart from an unfamiliar one.
        """
        if self.is_empty:
            return UNKNOWN_LABEL, 0.0, 0.0
        vector = normalise_embedding(embedding)
        if vector is None:
            return UNKNOWN_LABEL, 0.0, 0.0

        scores = self.matrix @ vector
        per_person = {}
        for index, label in enumerate(self.labels):
            score = float(scores[index])
            if label not in per_person or score > per_person[label]:
                per_person[label] = score
        ranked = sorted(per_person.items(), key=lambda item: (-item[1], item[0]))
        best_person, best_score = ranked[0]
        margin = best_score if len(ranked) == 1 else best_score - ranked[1][1]
        published = float(min(1.0, max(0.0, best_score)))
        label = best_person if best_score >= float(threshold) else UNKNOWN_LABEL
        return label, published, float(margin)

    def save_cache(self, cache_path, fingerprint):
        """Persist the gallery atomically, so a crash cannot leave half a file."""
        cache_path = Path(cache_path)
        cache_path.parent.mkdir(parents=True, exist_ok=True)
        descriptor, temporary_name = tempfile.mkstemp(
            prefix=f".{cache_path.name}.", dir=cache_path.parent
        )
        os.close(descriptor)
        temporary_path = Path(temporary_name)
        try:
            with temporary_path.open("wb") as handle:
                np.savez_compressed(
                    handle,
                    fingerprint=np.asarray(str(fingerprint)),
                    labels=np.asarray(self.labels, dtype="U"),
                    matrix=self.matrix,
                )
            os.replace(temporary_path, cache_path)
        finally:
            temporary_path.unlink(missing_ok=True)

    @classmethod
    def load_cache(cls, cache_path, expected_fingerprint):
        """Return the cached gallery, or ``None`` when it cannot be trusted."""
        cache_path = Path(cache_path)
        try:
            with np.load(cache_path, allow_pickle=False) as cached:
                stored = str(np.asarray(cached["fingerprint"]).reshape(-1)[0])
                matrix = np.asarray(cached["matrix"], dtype=np.float32)
                labels = tuple(
                    str(label) for label in np.asarray(cached["labels"]).reshape(-1)
                )
        except (OSError, ValueError, KeyError, EOFError, zipfile.BadZipFile):
            return None
        if stored != str(expected_fingerprint):
            return None
        if matrix.ndim != 2 or matrix.shape[1] != EMBEDDING_DIM:
            return None
        if matrix.shape[0] == 0 or matrix.shape[0] != len(labels):
            return None
        if not np.all(np.isfinite(matrix)):
            return None
        return cls(
            person_names=tuple(dict.fromkeys(labels)),
            labels=labels,
            matrix=matrix,
        )


def gallery_from_embeddings(embeddings):
    """Build a gallery from ``(person_id, unit_vector)`` pairs."""
    embeddings = list(embeddings)
    labels = tuple(person_id for person_id, _ in embeddings)
    if embeddings:
        matrix = np.stack(
            [np.asarray(vector, dtype=np.float32) for _, vector in embeddings]
        )
    else:
        matrix = np.zeros((0, EMBEDDING_DIM), dtype=np.float32)
    return FaceGallery(
        person_names=tuple(dict.fromkeys(labels)),
        labels=labels,
        matrix=matrix,
    )


def _read_image(path):
    try:
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    except cv2.error:
        return None
    if image is None or image.size == 0:
        return None
    return image


def _largest_face_box(detections):
    """The biggest detected face, i.e. the one the owner probably meant."""
    best_box = None
    best_area = 0.0
    for detection in detections or ():
        getter = getattr(detection, "getBoundingBox", None)
        if not callable(getter):
            continue
        box = getter()
        area = float(box.size.width) * float(box.size.height)
        if area > best_area:
            best_box = box
            best_area = area
    return best_box


def _square_crop(image, box, padding=ENROLLMENT_CROP_PADDING):
    """Crop a pixel square around a normalised face box, clamped to the image."""
    height, width = image.shape[:2]
    center_x = float(box.center.x) * width
    center_y = float(box.center.y) * height
    side = max(float(box.size.width) * width, float(box.size.height) * height) * (
        1.0 + 2.0 * padding
    )
    side_px = max(1, min(int(round(side)), min(width, height)))
    left = min(max(0, int(round(center_x - side_px / 2.0))), width - side_px)
    top = min(max(0, int(round(center_y - side_px / 2.0))), height - side_px)
    return image[top : top + side_px, left : left + side_px]


class _OakEmbeddingSession:
    """Host-fed YuNet detection plus ArcFace embedding on a private pipeline.

    The session only lives while the live camera pipeline is not running: it
    opens the device, embeds every gallery photo and releases it again.
    """

    def __init__(self, pipeline, detector_archive, arcface_blob_path):
        self._pipeline = pipeline
        self._detector_archive = detector_archive
        self._arcface_blob_path = arcface_blob_path
        self._detector_input = None
        self._detector_output = None
        self._embedder_input = None
        self._embedder_output = None
        self._stamp = None

    def start(self):
        detector = self._pipeline.create(ParsingNeuralNetwork)
        detector.setNNArchive(self._detector_archive)
        embedder = self._pipeline.create(dai.node.NeuralNetwork)
        embedder.setBlobPath(self._arcface_blob_path)
        embedder.setNumShavesPerInferenceThread(ARCFACE_SHAVES)
        self._detector_input = detector.input.createInputQueue()
        self._detector_output = detector.out.createOutputQueue(
            maxSize=4, blocking=False
        )
        self._embedder_input = embedder.input.createInputQueue()
        self._embedder_output = embedder.out.createOutputQueue(
            maxSize=4, blocking=False
        )
        self._stamp = dai.Clock.now()
        self._pipeline.start()
        return self

    def stop(self):
        """Stop the enrollment pipeline so the device is free again."""
        try:
            self._pipeline.stop()
        except Exception:
            # The pipeline is short-lived and its device is released when the
            # object goes away; a stop error must not fail the enrollment.
            pass

    def _send(self, node_input_queue, image, size):
        frame = dai.ImgFrame()
        frame.setCvFrame(cv2.resize(image, size), dai.ImgFrame.Type.BGR888p)
        self._stamp += datetime.timedelta(milliseconds=10)
        frame.setTimestamp(self._stamp)
        node_input_queue.send(frame)

    @staticmethod
    def _receive(output_queue, timeout=ENROLLMENT_TIMEOUT_SECONDS):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            packet = output_queue.tryGet()
            if packet is not None:
                return packet
            time.sleep(0.01)
        return None

    def embed(self, image):
        """Return the unit embedding of the largest face, or ``None``.

        ``None`` means the photo has no usable face. A device that stops
        answering raises instead: the next photo would not be embedded either,
        and the whole enrollment has to fall back to an empty gallery.
        """
        # Imported here: face_crop imports this module for the gallery types, so
        # a module-level import would be circular.
        from .face_crop import arcface_embedding

        self._send(self._detector_input, image, DETECTOR_INPUT_SIZE)
        packet = self._receive(self._detector_output)
        if packet is None:
            raise RuntimeError("the OAK did not answer the face detector")
        box = _largest_face_box(getattr(packet, "detections", ()))
        if box is None:
            return None
        crop = _square_crop(image, box)
        if crop.size == 0:
            return None
        self._send(self._embedder_input, crop, EMBEDDING_INPUT_SIZE)
        result = self._receive(self._embedder_output)
        if result is None:
            raise RuntimeError("the OAK did not answer the face embedder")
        return arcface_embedding(result)


def enroll_gallery_images(images, embed_image, logger=None):
    """Embed every readable photo that carries a face."""
    embeddings = []
    for person_id, path in images:
        image = _read_image(path)
        if image is None:
            _warn(logger, f"Skipping unreadable face photo {path}.")
            continue
        try:
            embedding = embed_image(image)
        except ValueError as error:
            _warn(logger, f"Skipping face photo {path}: {error}")
            continue
        if embedding is None:
            _warn(logger, f"Skipping face photo {path}: no face detected.")
            continue
        embeddings.append((person_id, embedding))
    return embeddings


def enroll_gallery_on_oak(images, yunet_blob_path, arcface_blob_path, logger=None):
    """Enroll the gallery on the device, before the live pipeline claims it."""
    detector_archive = create_yunet_archive(yunet_blob_path)
    with dai.Pipeline() as pipeline:
        session = _OakEmbeddingSession(pipeline, detector_archive, arcface_blob_path)
        session.start()
        try:
            return enroll_gallery_images(images, session.embed, logger=logger)
        finally:
            # The live camera pipeline is built right after this, so the device
            # has to be released here rather than at the end of the process.
            session.stop()


def load_or_enroll_gallery(
    faces_dir,
    yunet_blob_path,
    arcface_blob_path,
    blob_sha256="",
    embedder=None,
    logger=None,
):
    """Return the gallery for ``faces_dir``, enrolling it only on a cache miss."""
    faces_dir = Path(faces_dir)
    images = discover_gallery_images(faces_dir, logger=logger)
    if not images:
        return FaceGallery()

    fingerprint = gallery_fingerprint(faces_dir, images, blob_sha256)
    cache_path = faces_dir / CACHE_REL_PATH
    cached = FaceGallery.load_cache(cache_path, fingerprint)
    if cached is not None:
        return cached

    enroller = enroll_gallery_on_oak if embedder is None else embedder
    try:
        embeddings = enroller(
            images,
            yunet_blob_path,
            arcface_blob_path,
            logger=logger,
        )
    except Exception as error:
        _warn(logger, f"Face gallery enrollment failed: {error}")
        return FaceGallery()

    gallery = gallery_from_embeddings(embeddings)
    try:
        gallery.save_cache(cache_path, fingerprint)
    except OSError as error:
        # A read-only faces directory must not keep the camera from starting;
        # the gallery still works for this run, it is just enrolled again next
        # time.
        _warn(logger, f"Face gallery cache is not writable at {cache_path}: {error}")
    return gallery
