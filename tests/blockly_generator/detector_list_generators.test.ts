import { execFileSync } from "node:child_process";
import * as Blockly from "blockly";
import { Block } from "blockly/core/block";
import { Order, pythonGenerator } from "blockly/python";
import { modelBlocks } from "../../pib_blockly/pib_blockly_server/src/pib-blockly/program-blocks/model-blocks";
import {
  get_emotion_detections,
  get_face_recognition_detections,
  get_head_pose_detections,
  get_object_detections,
  get_qr_detections,
} from "../../pib_blockly/pib_blockly_server/src/pib-blockly/program-generators/model-generators";

type MockGenerator = typeof pythonGenerator & {
  definitions_: Record<string, string>;
};

function createMockGenerator(): MockGenerator {
  const generator = Object.create(pythonGenerator) as MockGenerator;
  generator.definitions_ = {};
  generator.provideFunction_ = (name: string, code: string) => {
    generator.definitions_[`FN_${name}`] = code.replace(
      generator.FUNCTION_NAME_PLACEHOLDER_,
      name,
    );
    return name;
  };
  return generator;
}

const SIX_FIELD_LIST = `[
            detection.label,
            detection.score,
            detection.x_min,
            detection.y_min,
            detection.x_max,
            detection.y_max,
        ]`;

const NINE_FIELD_LIST = `[
            detection.label,
            detection.score,
            detection.x_min,
            detection.y_min,
            detection.x_max,
            detection.y_max,
            _scalar(detection, "yaw_deg", "yaw"),
            _scalar(detection, "pitch_deg", "pitch"),
            _scalar(detection, "roll_deg", "roll"),
        ]`;

function expectReporterBlock(
  type: string,
  tooltipFragments: string[],
): void {
  const previousDefinition = Blockly.Blocks[type];
  Blockly.common.defineBlocks({ [type]: modelBlocks[type] });
  Blockly.Events.disable();
  const workspace = new Blockly.Workspace();

  try {
    const block = workspace.newBlock(type);
    expect(block.outputConnection?.getCheck()).toEqual(["Array"]);
    for (const fragment of tooltipFragments) {
      expect(block.getTooltip()).toContain(fragment);
    }
  } finally {
    workspace.dispose();
    Blockly.Events.enable();
    if (previousDefinition) {
      Blockly.Blocks[type] = previousDefinition;
    } else {
      delete Blockly.Blocks[type];
    }
  }
}

function generatedPython(
  generate: (block: Block, generator: MockGenerator) => [string, Order],
): string {
  const generator = createMockGenerator();
  generate({} as Block, generator);
  return Object.values(generator.definitions_).join("\n");
}

describe("get_object_detections", () => {
  it("defines a list reporter whose tooltip documents all six indices", () => {
    expectReporterBlock("get_object_detections", [
      "[label, score, x_min, y_min, x_max, y_max]",
      "indices 0 through 5",
    ]);
  });

  it("generates a fresh topic subscription and a flat six-field list per object", () => {
    const generator = createMockGenerator();
    const [code, order] = get_object_detections({} as Block, generator);

    expect(code).toBe("get_object_detections()");
    expect(order).toBe(Order.FUNCTION_CALL);

    const python = Object.values(generator.definitions_).join("\n");
    expect(python).toContain('"/detections/yolov6n_coco_640x640"');
    expect(python).toContain("subscription = node.create_subscription(");
    expect(python).toContain("node.destroy_subscription(subscription)");
    expect(python).toContain(SIX_FIELD_LIST);
    expect(python).toContain("for detection in message.detections");
  });

  it("generates an empty-list fallback and tears down the subscription", () => {
    const python = generatedPython(get_object_detections);
    expect(python).toContain(`if message is None:
        logging.warning("no object detections received")
        return []`);
    expect(python).toContain("for detection in message.detections");
    expect(python).toContain("node.destroy_subscription(subscription)");
  });
});

describe("get_qr_detections", () => {
  it("defines a list reporter whose tooltip documents all six indices", () => {
    expectReporterBlock("get_qr_detections", [
      "[label, score, x_min, y_min, x_max, y_max]",
      "indices 0 through 5",
    ]);
  });

  it("generates a fresh topic subscription and a flat six-field list per code", () => {
    const generator = createMockGenerator();
    const [code, order] = get_qr_detections({} as Block, generator);

    expect(code).toBe("get_qr_detections()");
    expect(order).toBe(Order.FUNCTION_CALL);

    const python = Object.values(generator.definitions_).join("\n");
    expect(python).toContain('"/detections/qr_code_detection_384x384"');
    expect(python).toContain("subscription = node.create_subscription(");
    expect(python).toContain("node.destroy_subscription(subscription)");
    expect(python).toContain(SIX_FIELD_LIST);
    expect(python).toContain("for detection in message.detections");
  });

  it("generates an empty-list fallback and tears down the subscription", () => {
    const python = generatedPython(get_qr_detections);
    expect(python).toContain(`if message is None:
        logging.warning("no qr detections received")
        return []`);
    expect(python).toContain("for detection in message.detections");
    expect(python).toContain("node.destroy_subscription(subscription)");
  });
});

describe("get_emotion_detections", () => {
  it("defines a list reporter whose tooltip documents all six indices", () => {
    expectReporterBlock("get_emotion_detections", [
      "[label, score, x_min, y_min, x_max, y_max]",
      "indices 0 through 5",
    ]);
  });

  it("generates a fresh topic subscription and a flat six-field list per face", () => {
    const generator = createMockGenerator();
    const [code, order] = get_emotion_detections({} as Block, generator);

    expect(code).toBe("get_emotion_detections()");
    expect(order).toBe(Order.FUNCTION_CALL);

    const python = Object.values(generator.definitions_).join("\n");
    expect(python).toContain('"/detections/emotion_recognition_crop"');
    expect(python).toContain("subscription = node.create_subscription(");
    expect(python).toContain("node.destroy_subscription(subscription)");
    expect(python).toContain(SIX_FIELD_LIST);
    expect(python).toContain("for detection in message.detections");
  });

  it("generates an empty-list fallback and tears down the subscription", () => {
    const python = generatedPython(get_emotion_detections);
    expect(python).toContain(`if message is None:
        logging.warning("no emotion detections received")
        return []`);
    expect(python).toContain("for detection in message.detections");
    expect(python).toContain("node.destroy_subscription(subscription)");
  });
});

describe("get_face_recognition_detections", () => {
  it("defines a list reporter whose tooltip documents all six indices", () => {
    expectReporterBlock("get_face_recognition_detections", [
      "[person_id, score, x_min, y_min, x_max, y_max]",
      "indices 0 through 5",
      "folder name",
    ]);
  });

  it("generates a fresh topic subscription and a flat six-field list per face", () => {
    const generator = createMockGenerator();
    const [code, order] = get_face_recognition_detections(
      {} as Block,
      generator,
    );

    expect(code).toBe("get_face_recognition_detections()");
    expect(order).toBe(Order.FUNCTION_CALL);

    const python = Object.values(generator.definitions_).join("\n");
    expect(python).toContain('"/detections/face_recognition_crop"');
    expect(python).toContain("subscription = node.create_subscription(");
    expect(python).toContain("node.destroy_subscription(subscription)");
    expect(python).toContain(SIX_FIELD_LIST);
    expect(python).toContain("for detection in message.detections");
  });

  it("generates an empty-list fallback and tears down the subscription", () => {
    const python = generatedPython(get_face_recognition_detections);
    expect(python).toContain(`if message is None:
        logging.warning("no face recognition detections received")
        return []`);
    expect(python).toContain("for detection in message.detections");
    expect(python).toContain("node.destroy_subscription(subscription)");
  });

  it("puts the recognized person's folder name in index 0 when executed", () => {
    const generator = createMockGenerator();
    get_face_recognition_detections({} as Block, generator);
    const definition = generator.definitions_.FN_get_face_recognition_detections;
    expect(definition).toBeDefined();

    const harness = `
import logging
import time

class DetectionArray:
    pass

class Det:
    def __init__(self, label, score, box):
        self.label = label
        self.score = score
        self.x_min, self.y_min, self.x_max, self.y_max = box

class Msg:
    def __init__(self, detections):
        self.detections = detections

class Subscription:
    pass

class Node:
    def __init__(self):
        self.callback = None
        self.topic = None
        self.destroyed = []

    def create_subscription(self, msg_type, topic, callback, qos):
        assert msg_type is DetectionArray, msg_type
        assert qos == 10, qos
        self.topic = topic
        self.callback = callback
        return Subscription()

    def destroy_subscription(self, subscription):
        self.destroyed.append(subscription)

node = Node()

class Rclpy:
    @staticmethod
    def spin_once(node, timeout_sec=0.0):
        assert timeout_sec == 0.1, timeout_sec
        node.callback(Msg([Det("Alice", 0.91, (10, 20, 110, 140))]))

rclpy = Rclpy()

${definition}

result = get_face_recognition_detections()
assert result == [["Alice", 0.91, 10, 20, 110, 140]], result
assert isinstance(result[0][0], str), result
assert node.topic == "/detections/face_recognition_crop", node.topic
assert len(node.destroyed) == 1, node.destroyed

node.destroyed.clear()
node.callback = None
class SilentNode(Node):
    def create_subscription(self, msg_type, topic, callback, qos):
        self.topic = topic
        return Subscription()

silent = SilentNode()
node = silent
empty = get_face_recognition_detections(timeout_sec=0.0)
assert empty == [], empty
assert len(silent.destroyed) == 1, silent.destroyed
`;

    execFileSync("python3", ["-c", harness], {
      encoding: "utf-8",
      stdio: ["pipe", "pipe", "pipe"],
    });
  });
});

describe("get_head_pose_detections", () => {
  it("defines a list reporter whose tooltip documents all nine indices", () => {
    expectReporterBlock("get_head_pose_detections", [
      "[label, score, x_min, y_min, x_max, y_max, yaw_deg, pitch_deg, roll_deg]",
      "indices 0 through 8",
    ]);
  });

  it("generates a fresh topic subscription and a flat nine-field list per face", () => {
    const generator = createMockGenerator();
    const [code, order] = get_head_pose_detections({} as Block, generator);

    expect(code).toBe("get_head_pose_detections()");
    expect(order).toBe(Order.FUNCTION_CALL);

    const python = Object.values(generator.definitions_).join("\n");
    expect(python).toContain('"/detections/head_pose_estimation_crop"');
    expect(python).toContain("subscription = node.create_subscription(");
    expect(python).toContain("node.destroy_subscription(subscription)");
    expect(python).toContain(NINE_FIELD_LIST);
    expect(python).toContain("for detection in message.detections");
    expect(python).toContain("detection.scalar_values");
  });

  it("generates an empty-list fallback and tears down the subscription", () => {
    const python = generatedPython(get_head_pose_detections);
    expect(python).toContain(`if message is None:
        logging.warning("no head pose detections received")
        return []`);
    expect(python).toContain("for detection in message.detections");
    expect(python).toContain("node.destroy_subscription(subscription)");
  });
});
