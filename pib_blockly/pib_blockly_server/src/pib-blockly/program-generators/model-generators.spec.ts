import {Block} from "blockly/core/block";
import {Order, pythonGenerator} from "blockly/python";
import {
    get_face_recognition_detections,
    imitate_hands,
    start_model,
    stop_model,
} from "./model-generators";
import {STOP_ALL_MODELS_VALUE} from "../program-blocks/model-blocks";

type MockGenerator = typeof pythonGenerator & {
    definitions_: Record<string, string>;
};

function createGenerator(values: Record<string, string> = {}): MockGenerator {
    const generator = Object.create(pythonGenerator) as MockGenerator;
    generator.definitions_ = {};
    generator.quote_ = (value: string) => `'${value}'`;
    generator.provideFunction_ = (name: string, code: string | string[]) => {
        const declaration = Array.isArray(code) ? code.join("\n") : code;
        generator.definitions_[`function_${name}`] = declaration.replace(
            generator.FUNCTION_NAME_PLACEHOLDER_,
            name,
        );
        return name;
    };
    generator.valueToCode = (_block: Block, name: string, order: number) => {
        expect(order).toBe(Order.NONE);
        return values[name] ?? "";
    };
    return generator;
}

function blockWithFields(fields: Record<string, string>): Block {
    return {
        getFieldValue: (name: string) => fields[name] ?? null,
    } as unknown as Block;
}

function definitions(generator: MockGenerator): string {
    return Object.values(generator.definitions_).join("\n");
}

describe("model generators", () => {
    it("generates SDK start code with the selected dropdown model", () => {
        const generator = createGenerator();

        expect(
            start_model(
                blockWithFields({MODEL_ID: "hand_tracking"}),
                generator,
            ),
        ).toBe("start_model_with_sdk('hand_tracking')\n");

        const declarations = definitions(generator);
        expect(declarations).toContain("import os");
        expect(declarations).toContain("from pib_sdk import Models");
        expect(declarations).toContain(
            "def start_model_with_sdk(model_id) -> None:",
        );
        expect(declarations).toContain(
            'rosbridge_host = os.getenv("ROSBRIDGE_HOST", "rosbridge-ws")',
        );
        expect(declarations).toContain(
            "with Models(host=rosbridge_host, port=9090) as models:",
        );
        expect(declarations).toContain("models.start_model(str(model_id))");
    });

    it("generates SDK stop code and falls back to hand_tracking", () => {
        const generator = createGenerator();

        expect(stop_model(blockWithFields({MODEL_ID: ""}), generator)).toBe(
            "stop_model_with_sdk('hand_tracking')\n",
        );

        const declarations = definitions(generator);
        expect(declarations).toContain("import os");
        expect(declarations).toContain("from pib_sdk import Models");
        expect(declarations).toContain(
            "def stop_model_with_sdk(model_id) -> None:",
        );
        expect(declarations).toContain("models.stop_model(str(model_id))");
    });

    it("generates SDK stop-all code without a model id", () => {
        const generator = createGenerator();

        expect(
            stop_model(
                blockWithFields({MODEL_ID: STOP_ALL_MODELS_VALUE}),
                generator,
            ),
        ).toBe("stop_all_models_with_sdk()\n");

        const declarations = definitions(generator);
        expect(declarations).toContain("from pib_sdk import Models");
        expect(declarations).toContain("def stop_all_models_with_sdk() -> None:");
        expect(declarations).toContain("models.stop_all_models()");
        expect(declarations).not.toContain("models.stop_model(");
    });

    it("generates get_face_recognition_detections with the crop topic", () => {
        const generator = createGenerator();

        expect(
            get_face_recognition_detections({} as Block, generator),
        ).toEqual(["get_face_recognition_detections()", Order.FUNCTION_CALL]);

        const declarations = definitions(generator);
        expect(declarations).toContain("import sys");
        expect(declarations).toContain("import logging");
        expect(declarations).toContain("import rclpy");
        expect(declarations).toContain("import time");
        expect(declarations).toContain(
            "from datatypes.msg import DetectionArray",
        );
        expect(declarations).toContain(
            '"/detections/face_recognition_crop"',
        );
        expect(declarations).toContain(
            "subscription = node.create_subscription(",
        );
        expect(declarations).toContain(
            "node.destroy_subscription(subscription)",
        );
        expect(declarations).toContain(
            "logging.warning(\"no face recognition detections received\")",
        );
        expect(declarations).toContain("detection.label");
        expect(declarations).toContain("for detection in message.detections");
    });

    it("generates imitate_hands with side and parts", () => {
        const generator = createGenerator();

        expect(
            imitate_hands(
                blockWithFields({SIDE: "left", PARTS: "fingers"}),
                generator,
            ),
        ).toBe("imitate_hands('left', 'fingers')\n");

        const declarations = definitions(generator);
        expect(declarations).toContain("import math");
        expect(declarations).toContain("from pib_sdk.backend import BackendClient");
        expect(declarations).toContain(
            "from pib_sdk.features.hand_imitation import HandImitationMapper",
        );
        expect(declarations).toContain("from datatypes.srv import ApplyJointTrajectory");
        expect(declarations).toContain(
            "from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint",
        );
        expect(declarations).toContain("/detections/hand_tracking_fast");
        expect(declarations).toContain("def imitate_hands(side: str = \"both\", parts: str = \"all\") -> None:");
        expect(declarations).toContain("_imitate_hands_state");
        // Native joint-space radians, never legacy zero-centered centidegrees.
        expect(declarations).not.toContain("cdeg * math.pi / 18000.0");
        expect(declarations).not.toContain("a_idx * 5000.0");
        expect(declarations).toContain("_JOINT_LIMITS_RAD");
        expect(declarations).toContain('"shoulder_vertical_left": (0.0, 3.14159)');
        expect(declarations).toContain('"elbow_left": (0.0, 2.35619)');
        expect(declarations).toContain('"upper_arm_left_rotation": (-1.5708, 1.5708)');
        expect(declarations).toContain('"index_left_stretch": (0.0, 1.5708)');
        expect(declarations).toContain('"thumb_left_stretch": (0.0, 1.5708)');
        expect(declarations).toContain('"thumb_left_opposition": (0.0, 2.0944)');
        // The left arm rotation joints drive the mirror image of the right arm:
        // measured on the robot, both need the negative sign.
        expect(declarations).toContain(
            'targets["lower_arm_left_rotation"] = -9000.0 * cdeg_to_rad',
        );
        expect(declarations).not.toContain(
            'targets["lower_arm_left_rotation"] = 9000.0 * cdeg_to_rad',
        );
        expect(declarations).toContain("targets[\"upper_arm_left_rotation\"] = (\n                        -0.5 * sh_h");
        expect(declarations).not.toContain("targets[\"upper_arm_left_rotation\"] = (\n                        0.5 * sh_h");
        expect(declarations).toContain("mapper.map_hand(");
        expect(declarations).toContain("roi_size");
        expect(declarations).toContain("point.positions = rads");
        expect(declarations).toContain(
            "def _clamp_joint(name, val_rad):",
        );

        // Rejection handling: only an accepted response may move the deadband
        // baseline, otherwise a rejected trajectory would never be retried.
        expect(declarations).toContain("def _settle_pending() -> None:");
        expect(declarations).toContain('"pending_rad": None');
        expect(declarations).toContain('"pending_no_hand": False');
        expect(declarations).toContain('"last_rad": {}');
        expect(declarations).toContain('"last_reject_log": 0.0');
        expect(declarations).toContain("logging.warning(");
        expect(declarations).toContain('_imitate_hands_state["last_rad"].update(pending_rad)');
        expect(declarations).toContain('_imitate_hands_state["pending_rad"] = dict(zip(names, rads))');
    });
});
