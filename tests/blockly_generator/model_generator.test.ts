import { execFileSync } from "node:child_process";
import { Block } from "blockly/core/block";
import { Order, pythonGenerator } from "blockly/python";
import {
  imitate_hands,
  start_model,
  stop_model,
} from "../../pib_blockly/pib_blockly_server/src/pib-blockly/program-generators/model-generators";
import {
  getModelDropdownOptions,
  getStopModelDropdownOptions,
  STOP_ALL_MODELS_VALUE,
} from "../../pib_blockly/pib_blockly_server/src/pib-blockly/program-blocks/model-blocks";

type MockGenerator = typeof pythonGenerator & {
  definitions_: Record<string, string>;
  provideFunction_: (name: string, code: string) => string;
  valueToCode: (
    block: Block,
    name: string,
    order: Order,
  ) => string;
};

function createMockGenerator(
  values: Record<string, string> = {},
): MockGenerator {
  const definitions: Record<string, string> = {};
  const generator = Object.create(pythonGenerator) as MockGenerator;
  generator.definitions_ = definitions;
  generator.quote_ = (value: string) => `'${value}'`;
  generator.provideFunction_ = (name: string, code: string) => {
    const resolved = code
      .split(generator.FUNCTION_NAME_PLACEHOLDER_)
      .join(name);
    definitions[`FN_${name}`] = resolved;
    return name;
  };
  generator.valueToCode = (_block, name, order) => {
    expect(order).toBe(Order.NONE);
    return values[name] ?? "";
  };
  return generator;
}

function modelFieldBlock(modelId: string): Block {
  return {
    getFieldValue: (field: string) => {
      if (field === "MODEL_ID") return modelId;
      throw new Error(`unexpected field ${field}`);
    },
  } as unknown as Block;
}

function joinedDefs(generator: MockGenerator): string {
  return Object.values(generator.definitions_).join("\n");
}

describe("start_model generator", () => {
  it("starts the selected model through the SDK", () => {
    const generator = createMockGenerator();
    const code = start_model(modelFieldBlock("hand_tracking"), generator);

    expect(code).toBe("start_model_with_sdk('hand_tracking')\n");
    const defs = joinedDefs(generator);
    expect(defs).toContain("from pib_sdk import Models");
    expect(defs).toContain(
      "with Models(host=rosbridge_host, port=9090) as models:",
    );
    expect(defs).toContain("models.start_model(str(model_id))");
    expect(defs).not.toContain("StartModel");
    expect(defs).not.toContain("rclpy");
  });
});

describe("stop_model generator", () => {
  it("stops the selected model through the SDK", () => {
    const generator = createMockGenerator();
    const code = stop_model(modelFieldBlock("face_detection"), generator);

    expect(code).toBe("stop_model_with_sdk('face_detection')\n");
    const defs = joinedDefs(generator);
    expect(defs).toContain("from pib_sdk import Models");
    expect(defs).toContain("models.stop_model(str(model_id))");
    expect(defs).not.toContain("StopModel");
    expect(defs).not.toContain("rclpy");
  });

  it("stops every model this program owns when All is selected", () => {
    const generator = createMockGenerator();
    const code = stop_model(modelFieldBlock(STOP_ALL_MODELS_VALUE), generator);

    expect(code).toBe("stop_all_models_with_sdk()\n");
    expect(code).not.toMatch(/stop_model\(/);
    expect(code).not.toMatch(/'[^']+'/);
    expect(code).not.toMatch(/"[^"]+"/);

    const defs = joinedDefs(generator);
    expect(defs).toContain("from pib_sdk import Models");
    expect(defs).toContain("models.stop_all_models()");
    expect(defs).not.toMatch(/stop_all_models\([^)]+\)/);
    expect(defs).not.toContain("models.stop_model(");
  });
});

function imitateHandsBlock(side: string, parts: string): Block {
  return {
    getFieldValue: (field: string) => {
      if (field === "SIDE") return side;
      if (field === "PARTS") return parts;
      throw new Error(`unexpected field ${field}`);
    },
  } as unknown as Block;
}

describe("imitate_hands generator", () => {
  it("emits a call with dropdown side and parts", () => {
    const generator = createMockGenerator();
    const code = imitate_hands(
      imitateHandsBlock("both", "all"),
      generator,
    );
    expect(code).toBe("imitate_hands('both', 'all')\n");
    const defs = joinedDefs(generator);
    expect(defs).toContain("hand_tracking_fast");
    expect(defs).toContain("apply_joint_trajectory_client");
    expect(defs).not.toContain("BusPriority");
    // Native joint-space radians: the legacy zero-centered centidegree path is gone.
    expect(defs).not.toContain("cdeg * math.pi / 18000.0");
    expect(defs).not.toContain("a_idx * 5000.0");
    expect(defs).toContain("from pib_sdk.backend import BackendClient");
    expect(defs).toContain(
      "from pib_sdk.features.hand_imitation import HandImitationMapper",
    );
    expect(defs).toContain("point.positions = rads");
    expect(defs).toContain('"shoulder_vertical_left": (0.0, 3.14159)');
    expect(defs).toContain('"elbow_right": (0.0, 2.35619)');
    expect(defs).toContain('"index_right_stretch": (0.0, 1.5708)');
    expect(defs).toContain('"thumb_right_stretch": (0.0, 1.5708)');
    expect(defs).toContain('"thumb_right_opposition": (0.0, 2.0944)');
    expect(defs).toContain("mapper.map_hand(");
    expect(defs).toContain('_imitate_hands_state["last_rad"]');
    expect(defs).toContain("def _settle_pending() -> None:");
  });

  it("executes generated helper with mock ROS and detection message", () => {
    const generator = createMockGenerator();
    imitate_hands(imitateHandsBlock("both", "all"), generator);
    const imitateDef = generator.definitions_.FN_imitate_hands;
    expect(imitateDef).toBeDefined();

    const harness = `
import math
import logging
import os
import sys
import time
from urllib.parse import urlparse

class DetectionArray:
    pass

class ApplyJointTrajectory:
    class Request:
        pass

class JointTrajectory:
    pass

class JointTrajectoryPoint:
    pass

class MotorResult:
    def __init__(self, motor_name="", successful=True, error_code="", detail=""):
        self.motor_name = motor_name
        self.successful = successful
        self.error_code = error_code
        self.detail = detail

class Resp:
    def __init__(self, successful=True, results=None):
        self.successful = successful
        self.results = list(results or [])

class Future:
    def __init__(self, response=None):
        self._response = response if response is not None else Resp(successful=True)
        self._done = True
    def done(self):
        return self._done
    def result(self):
        return self._response

class Det:
    def __init__(self, handedness, keypoints, roi_size=None):
        self.scalar_names = ["handedness"]
        self.scalar_values = [handedness]
        if roi_size is not None:
            self.scalar_names.append("roi_size")
            self.scalar_values.append(roi_size)
        self.keypoint_x = [p[0] for p in keypoints]
        self.keypoint_y = [p[1] for p in keypoints]
        self.keypoint_z = [p[2] for p in keypoints]

class Msg:
    def __init__(self, detections):
        self.detections = detections
        self.frame_width = 1280.0
        self.frame_height = 720.0

calls = []
class Client:
    def call_async(self, request):
        jt = request.joint_trajectory
        # Native joint radians straight off the message - no centidegree round-trip.
        calls.append((list(jt.joint_names), list(jt.points[0].positions)))
        return Future(Resp(successful=True))

apply_joint_trajectory_client = Client()

class Node:
    def create_subscription(self, *args, **kwargs):
        return object()

node = Node()

backend_inits = []
class BackendClient:
    def __init__(self, host="localhost", port=5000, timeout=10.0):
        backend_inits.append((host, port, timeout))

mapper_calls = []
mapper_resets = []
class HandImitationMapper:
    def __init__(self, backend=None):
        self.backend = backend
        self.joint_limits = {
            "index_left_stretch": (0.0, 1.5708),
            "index_right_stretch": (0.0, 1.5708),
            "middle_left_stretch": (0.0, 1.5708),
            "middle_right_stretch": (0.0, 1.5708),
            "ring_left_stretch": (0.0, 1.5708),
            "ring_right_stretch": (0.0, 1.5708),
            "pinky_left_stretch": (0.0, 1.5708),
            "pinky_right_stretch": (0.0, 1.5708),
            "thumb_left_stretch": (0.0, 1.5708),
            "thumb_right_stretch": (0.0, 1.5708),
            "thumb_left_opposition": (0.0, 2.0944),
            "thumb_right_opposition": (0.0, 2.0944),
        }

    def reset(self, side=None):
        mapper_resets.append(side)

    def map_hand(self, kx, ky, kz, *, side, frame_width, roi_size=None):
        mapper_calls.append((side, frame_width, roi_size, len(kx)))
        # Encode pose from keypoint 8 z/x so test exercises open (0.0), bent (0.8), closed (1.5708)
        mode = kz[8]
        if mode < 0.0:
            u = 0.0
        elif mode > 0.5:
            u = 1.0
        else:
            u = 0.5
        return {
            f"index_{side}_stretch": u * 1.5708,
            f"middle_{side}_stretch": u * 1.5708,
            f"ring_{side}_stretch": u * 1.5708,
            f"pinky_{side}_stretch": u * 1.5708,
            f"thumb_{side}_stretch": u * 1.5708,
            f"thumb_{side}_opposition": u * 2.0944,
        }

def _hand_with_mode(mode_z):
    kps = [(640.0 + i * 5.0, 360.0 + i * 2.0, 0.0) for i in range(21)]
    kps[0] = (640.0, 360.0, 0.0)
    kps[8] = (680.0, 376.0, mode_z)
    return kps

spin_seq = {"count": 0}
def spin_once(node, timeout_sec=0.0):
    spin_seq["count"] += 1
    if spin_seq["count"] == 2:
        # Inject a person's right hand (mirrors to robot left) with bent fingers + roi_size=0.32
        _imitate_hands_state["msg"] = Msg([Det(0.9, _hand_with_mode(0.25), roi_size=0.32)])
        _imitate_hands_state["seq"] = 1

class _Rclpy:
    spin_once = staticmethod(spin_once)

rclpy = _Rclpy()
sys.modules["rclpy"] = rclpy

${imitateDef}

NATIVE_LIMITS = {
    "shoulder_vertical_left": (0.0, 3.14159),
    "shoulder_vertical_right": (0.0, 3.14159),
    "shoulder_horizontal_left": (0.0, 3.14159),
    "shoulder_horizontal_right": (0.0, 3.14159),
    "elbow_left": (0.0, 2.35619),
    "elbow_right": (0.0, 2.35619),
    "upper_arm_left_rotation": (-1.5708, 1.5708),
    "upper_arm_right_rotation": (-1.5708, 1.5708),
    "lower_arm_left_rotation": (-1.5708, 1.5708),
    "lower_arm_right_rotation": (-1.5708, 1.5708),
    "index_left_stretch": (0.0, 1.5708),
    "index_right_stretch": (0.0, 1.5708),
    "middle_left_stretch": (0.0, 1.5708),
    "middle_right_stretch": (0.0, 1.5708),
    "ring_left_stretch": (0.0, 1.5708),
    "ring_right_stretch": (0.0, 1.5708),
    "pinky_left_stretch": (0.0, 1.5708),
    "pinky_right_stretch": (0.0, 1.5708),
    "thumb_left_stretch": (0.0, 1.5708),
    "thumb_right_stretch": (0.0, 1.5708),
    "thumb_left_opposition": (0.0, 2.0944),
    "thumb_right_opposition": (0.0, 2.0944),
}

def assert_native_limits(names, values):
    assert names, "no joints emitted"
    assert len(names) == len(values), (names, values)
    for name, value in zip(names, values):
        assert name in NATIVE_LIMITS, f"unknown joint {name!r}"
        low, high = NATIVE_LIMITS[name]
        assert low - 1e-6 <= value <= high + 1e-6, (name, value)
        assert abs(value) <= 4.0, (name, value)

cdeg_to_rad_expected = math.pi / 18000.0

_imitate_hands_state["last_rad"].clear()
_imitate_hands_state["last_seq"] = -1
_imitate_hands_state["seq"] = 0
_imitate_hands_state["msg"] = None
_imitate_hands_state["sub"] = None
_imitate_hands_state["future"] = None
_imitate_hands_state["pending_rad"] = None
_imitate_hands_state["pending_no_hand"] = False
_imitate_hands_state["no_hand_sent"] = False
_imitate_hands_state["last_reject_log"] = 0.0
_imitate_hands_state["mapper"] = None

# --- active left (person right) hand -------------------------------------
imitate_hands("both", "all")
assert len(backend_inits) == 1, backend_inits
assert backend_inits[0][0] == "flask-app" and backend_inits[0][1] == 5000
assert mapper_calls[-1] == ("left", 1280.0, 0.32, 21), mapper_calls
assert "right" in mapper_resets, mapper_resets
assert len(calls) == 1, calls
names, rads = calls[0]
by_name = dict(zip(names, rads))
assert_native_limits(names, rads)
assert "elbow_left" in by_name
assert "thumb_left_stretch" in by_name
assert abs(by_name["elbow_left"] - (math.pi / 4.0 + 2500.0 * cdeg_to_rad_expected)) < 1e-6
assert abs(by_name["lower_arm_left_rotation"] - (-9000.0 * cdeg_to_rad_expected)) < 1e-6
assert by_name["upper_arm_left_rotation"] < 0.0, by_name["upper_arm_left_rotation"]
assert abs(by_name["index_left_stretch"] - 0.5 * 1.5708) < 1e-6
assert abs(by_name["thumb_left_stretch"] - 0.5 * 1.5708) < 1e-6
assert abs(by_name["thumb_left_opposition"] - 0.5 * 2.0944) < 1e-6
assert abs(_imitate_hands_state["last_rad"]["index_left_stretch"] - 0.5 * 1.5708) < 1e-9

# New frame with identical hand position -> deadband suppresses send
_imitate_hands_state["seq"] = 2
calls.clear()
imitate_hands("both", "all")
assert calls == [], "deadband should suppress unchanged joint targets on new frame"

# --- rest pose (no hands) resets mapper & emits rest arms ----------------
mapper_resets.clear()
_imitate_hands_state["msg"] = Msg([])
_imitate_hands_state["seq"] = 3
imitate_hands("both", "all")
assert None in mapper_resets, "missing hands must reset mapper EMA state"
assert len(calls) == 1, calls
rest_by_name = dict(zip(calls[0][0], calls[0][1]))
assert_native_limits(list(rest_by_name.keys()), list(rest_by_name.values()))
assert abs(rest_by_name["shoulder_horizontal_left"] - 0.17) < 1e-9
assert abs(rest_by_name["shoulder_horizontal_right"] - 0.17) < 1e-9
assert abs(rest_by_name["shoulder_vertical_left"] - 0.20) < 1e-9
assert abs(rest_by_name["shoulder_vertical_right"] - 0.30) < 1e-9
assert abs(rest_by_name["elbow_left"] - 0.7854) < 1e-9
assert abs(rest_by_name["elbow_right"] - 0.87) < 1e-9
assert abs(rest_by_name["lower_arm_right_rotation"] - (-0.19)) < 1e-9

# --- active right (person left) hand without roi_size -> passes None -----
calls.clear()
_imitate_hands_state["msg"] = Msg([Det(0.1, _hand_with_mode(0.25))])
_imitate_hands_state["seq"] = 4
imitate_hands("both", "all")
assert mapper_calls[-1] == ("right", 1280.0, None, 21), mapper_calls
assert len(calls) == 1, calls
right_names, right_rads = calls[0]
right_by_name = dict(zip(right_names, right_rads))
assert_native_limits(right_names, right_rads)
assert abs(right_by_name["lower_arm_right_rotation"] - (-7400.0 * cdeg_to_rad_expected)) < 1e-6
assert abs(right_by_name["elbow_right"] - (math.pi / 4.0 + 3700.0 * cdeg_to_rad_expected)) < 1e-6
assert abs(right_by_name["index_right_stretch"] - 0.5 * 1.5708) < 1e-6
assert abs(right_by_name["thumb_right_stretch"] - 0.5 * 1.5708) < 1e-6

# --- stretched hand hits exact 0.0 rad open endstop ----------------------
calls.clear()
_imitate_hands_state["msg"] = Msg([Det(0.9, _hand_with_mode(-1.0), roi_size=0.25)])
_imitate_hands_state["seq"] = 5
imitate_hands("both", "all")
assert len(calls) == 1, calls
stretched_by_name = dict(zip(calls[0][0], calls[0][1]))
assert_native_limits(list(stretched_by_name.keys()), list(stretched_by_name.values()))
assert abs(stretched_by_name["index_left_stretch"] - 0.0) < 1e-9
assert abs(stretched_by_name["thumb_left_stretch"] - 0.0) < 1e-9
assert abs(stretched_by_name["thumb_left_opposition"] - 0.0) < 1e-9

# --- closed fist hits exact 1.5708 / 2.0944 rad closed endstop -----------
calls.clear()
_imitate_hands_state["msg"] = Msg([Det(0.9, _hand_with_mode(1.0), roi_size=0.25)])
_imitate_hands_state["seq"] = 6
imitate_hands("both", "all")
assert len(calls) == 1, calls
closed_by_name = dict(zip(calls[0][0], calls[0][1]))
assert_native_limits(list(closed_by_name.keys()), list(closed_by_name.values()))
assert abs(closed_by_name["index_left_stretch"] - 1.5708) < 1e-6
assert abs(closed_by_name["thumb_left_stretch"] - 1.5708) < 1e-6
assert abs(closed_by_name["thumb_left_opposition"] - 2.0944) < 1e-6
`;

    execFileSync("python3", ["-c", harness], {
      encoding: "utf-8",
      stdio: ["pipe", "pipe", "pipe"],
    });
  });

  it("retries rejected trajectories instead of caching them as reached", () => {
    const generator = createMockGenerator();
    imitate_hands(imitateHandsBlock("both", "all"), generator);
    const imitateDef = generator.definitions_.FN_imitate_hands;
    expect(imitateDef).toBeDefined();

    const harness = `
import math
import logging
import os
import sys
import time
from urllib.parse import urlparse

class DetectionArray:
    pass

class ApplyJointTrajectory:
    class Request:
        pass

class JointTrajectory:
    pass

class JointTrajectoryPoint:
    pass

class MotorResult:
    def __init__(self, motor_name="", successful=True, error_code="", detail=""):
        self.motor_name = motor_name
        self.successful = successful
        self.error_code = error_code
        self.detail = detail

class Resp:
    def __init__(self, successful=True, results=None):
        self.successful = successful
        self.results = list(results or [])

class Future:
    def __init__(self, response=None):
        self._response = response if response is not None else Resp(successful=True)
        self._done = True
    def done(self):
        return self._done
    def result(self):
        return self._response

class Det:
    def __init__(self, handedness, keypoints):
        self.scalar_names = ["handedness", "roi_size"]
        self.scalar_values = [handedness, 0.25]
        self.keypoint_x = [p[0] for p in keypoints]
        self.keypoint_y = [p[1] for p in keypoints]
        self.keypoint_z = [p[2] for p in keypoints]

class Msg:
    def __init__(self, detections):
        self.detections = detections
        self.frame_width = 1280.0
        self.frame_height = 720.0

calls = []
responses = [
    Resp(
        successful=False,
        results=[MotorResult("elbow_left", False, "out_of_range", "0.000000 rad > 2.356190 rad")],
    ),
]

class Client:
    def call_async(self, request):
        jt = request.joint_trajectory
        calls.append((list(jt.joint_names), list(jt.points[0].positions)))
        if responses:
            return Future(responses.pop(0))
        return Future(Resp(successful=True))

apply_joint_trajectory_client = Client()

class Node:
    def create_subscription(self, *args, **kwargs):
        return object()

node = Node()

class BackendClient:
    def __init__(self, host="localhost", port=5000, timeout=10.0):
        pass

class HandImitationMapper:
    def __init__(self, backend=None):
        self.joint_limits = {}
    def reset(self, side=None):
        pass
    def map_hand(self, kx, ky, kz, *, side, frame_width, roi_size=None):
        return {
            f"index_{side}_stretch": 0.75,
            f"middle_{side}_stretch": 0.75,
            f"ring_{side}_stretch": 0.75,
            f"pinky_{side}_stretch": 0.75,
            f"thumb_{side}_stretch": 0.75,
            f"thumb_{side}_opposition": 1.0,
        }

warnings = []
logging.warning = lambda message, *args, **kwargs: warnings.append(str(message))

kps = [(640.0 + i * 5.0, 360.0 + i * 2.0, 0.0) for i in range(21)]

spin_seq = {"count": 0}
def spin_once(node, timeout_sec=0.0):
    spin_seq["count"] += 1
    if spin_seq["count"] == 2:
        _imitate_hands_state["msg"] = Msg([Det(0.9, kps)])
        _imitate_hands_state["seq"] = 1

class _Rclpy:
    spin_once = staticmethod(spin_once)

rclpy = _Rclpy()
sys.modules["rclpy"] = rclpy

${imitateDef}

_imitate_hands_state["last_rad"].clear()
_imitate_hands_state["last_seq"] = -1
_imitate_hands_state["seq"] = 0
_imitate_hands_state["msg"] = None
_imitate_hands_state["sub"] = None
_imitate_hands_state["future"] = None
_imitate_hands_state["pending_rad"] = None
_imitate_hands_state["pending_no_hand"] = False
_imitate_hands_state["no_hand_sent"] = False
_imitate_hands_state["last_reject_log"] = 0.0
_imitate_hands_state["mapper"] = None

# Frame 1: the service rejects the trajectory (out_of_range).
imitate_hands("both", "all")
assert len(calls) == 1, calls
assert len(warnings) == 1, warnings
assert "rejected" in warnings[0], warnings[0]
assert "elbow_left" in warnings[0], warnings[0]
assert "out_of_range" in warnings[0], warnings[0]
# A rejection must not be remembered as reached.
assert _imitate_hands_state["last_rad"] == {}, _imitate_hands_state["last_rad"]
assert _imitate_hands_state["future"] is None
assert _imitate_hands_state["pending_rad"] is None
assert _imitate_hands_state["pending_no_hand"] is False

# Frame 2: same targets are retried, not suppressed by the deadband.
_imitate_hands_state["seq"] = 2
imitate_hands("both", "all")
assert len(calls) == 2, calls
assert calls[1][0] == calls[0][0], (calls[0][0], calls[1][0])
for first, second in zip(calls[0][1], calls[1][1]):
    assert abs(first - second) < 1e-12, (first, second)
# This time the service accepted, so the baseline is committed.
assert _imitate_hands_state["last_rad"] != {}
for name, rad in zip(calls[1][0], calls[1][1]):
    assert abs(_imitate_hands_state["last_rad"][name] - rad) < 1e-12, name

# Frame 3: once accepted, the deadband does suppress unchanged targets.
_imitate_hands_state["seq"] = 3
imitate_hands("both", "all")
assert len(calls) == 2, "deadband should suppress only after a successful response"
`;

    execFileSync("python3", ["-c", harness], {
      encoding: "utf-8",
      stdio: ["pipe", "pipe", "pipe"],
    });
  });
});

describe("stop_model dropdown", () => {
  it("always offers All with a sentinel that cannot collide with a model id", () => {
    const stopOptions = getStopModelDropdownOptions();
    const startOptions = getModelDropdownOptions();

    expect(stopOptions[0]).toEqual(["All", STOP_ALL_MODELS_VALUE]);
    expect(STOP_ALL_MODELS_VALUE.startsWith("__")).toBe(true);
    expect(stopOptions.filter(([label]) => label === "All")).toHaveLength(1);
    expect(startOptions.some(([, value]) => value === STOP_ALL_MODELS_VALUE)).toBe(
      false,
    );
  });
});
