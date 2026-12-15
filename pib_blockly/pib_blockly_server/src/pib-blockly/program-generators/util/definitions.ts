import {pythonGenerator} from "blockly/python";

/**
 * Add module-level definitions (imports, helper functions) to the generated file.
 *
 * Blockly's own code generators collect these in ``definitions_``; the 13.x typings
 * mark that field protected, so the access lives here once instead of being cast in
 * every generator.
 */
export function addDefinitions(
    generator: typeof pythonGenerator,
    definitions: Record<string, string>,
): void {
    const target = generator as unknown as {definitions_: Record<string, string>};
    Object.assign(target.definitions_, definitions);
}

// imports

export const IMPORT_RCLPY = "import rclpy";
export const IMPORT_NUMPY = "import numpy as np";
export const IMPORT_CV2 = "import cv2";
export const IMPORT_SYS = "import sys";
export const IMPORT_OS = "import os";
export const IMPORT_DATETIME = "import datetime";
export const IMPORT_TIME = "import time";
export const IMPORT_LOGGING = "import logging";
export const IMPORT_ATEXIT = "import atexit";
export const IMPORT_SIGNAL = "import signal";
export const IMPORT_PARAMIKO = "import paramiko";
export const IMPORT_PIB_SDK = "import pib_sdk";
export const IMPORT_PIB_SDK_IK =
    "from pib_sdk import ik_deg, Write, right_arm, left_arm";
export const IMPORT_PIB_SDK_REP103 =
    "from pib_sdk.kinematics import from_rep103, to_rep103";
export const IMPORT_PIB_SDK_POSES =
    "from pib_sdk.features.poses import save_current_pose, list_poses, get_pose";
export const IMPORT_PIB_SDK_PLAY_POSE_SEQUENCE_TIMED =
    "from pib_sdk.features.poses import play_pose_sequence_timed";
export const IMPORT_PIB_SDK_POSE_CONTROL =
    "from pib_sdk.control import All, _expand_motor_specs";
export const IMPORT_PIB_SDK_TELEMETRY =
    "from pib_sdk.telemetry import Telemetry";
export const IMPORT_PIB_SDK_BACKEND =
    "from pib_sdk.backend import BackendClient";
export const IMPORT_PIB_SDK_CAMERA =
    "from pib_sdk.features.camera import Camera";
export const IMPORT_PIB_SDK_IMU = "from pib_sdk.features.imu import IMU";
export const IMPORT_PIB_SDK_HAND_IMITATION =
    "from pib_sdk.features.hand_imitation import HandImitationMapper";
export const IMPORT_PIB_SDK_MODELS = "from pib_sdk import Models";
export const IMPORT_MATH = "import math";
export const IMPORT_URLPARSE = "from urllib.parse import urlparse";
export const IMPORT_PLAY_AUDIO_FROM_SPREECH =
    "from datatypes.srv import PlayAudioFromSpeech";
export const IMPORT_PLAY_AUDIO_FROM_FILE =
    "from datatypes.srv import PlayAudioFromFile";
export const IMPORT_SET_VOLUME = "from datatypes.srv import SetVolume";
export const IMPORT_APPLY_JOINT_TRAJECTORY =
    "from datatypes.srv import ApplyJointTrajectory";
export const IMPORT_GET_JOINT_POSITION =
    "from datatypes.srv import GetJointPosition";
export const IMPORT_JOINT_TRAJECTORY_MESSAGES =
    "from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint";
export const IMPORT_POSE_CLIENT = "from pib_api_client import pose_client";
export const IMPORT_SET_SOLID_STATE_RELAY =
    "from datatypes.srv import SetSolidStateRelay";
export const IMPORT_VISION_PROMPT = "from datatypes.srv import VisionPrompt";
export const IMPORT_SOLID_STATE_RELAY_STATE =
    "from datatypes.msg import SolidStateRelayState";
export const IMPORT_INT32 = "from std_msgs.msg import Int32";
export const IMPORT_DETECTION_ARRAY =
    "from datatypes.msg import DetectionArray";

// ros

export const INIT_ROS = `
rclpy.init()
node = rclpy.create_node("blockly_node")
`;

export const INIT_PIB_SDK_POSE_BACKEND = `
rosbridge_host = os.getenv("ROSBRIDGE_HOST", "rosbridge-ws")
backend_url = urlparse(
    os.getenv("FLASK_API_BASE_URL", "http://flask-app:5000")
)
pose_backend = BackendClient(
    host=backend_url.hostname or "flask-app",
    port=backend_url.port or 5000,
)
`;

// logging

export const CONFIGURE_LOGGING = `
# configure the python-logger
stdout_handler = logging.StreamHandler(sys.stdout)
stdout_handler.setLevel(logging.INFO)
stdout_handler.addFilter(lambda rec: rec.levelno <= logging.INFO)
stderr_handler = logging.StreamHandler()
stderr_handler.setLevel(logging.WARNING)
logging.basicConfig(
    level=logging.INFO,
    handlers=[stdout_handler, stderr_handler],
    format="[%(levelname)s] [%(asctime)s]: %(message)s",
    datefmt="%y-%m-%d %H:%M:%S", force=True
)
`;

// play-audio-from-speech

export const INIT_PLAY_AUDIO_FROM_SPEECH_CLIENT = `
play_audio_from_speech_client = node.create_client(
    PlayAudioFromSpeech, 
    'play_audio_from_speech'
)

logging.info(f"waiting for 'play_audio_from_speech' service to become available...")
play_audio_from_speech_client.wait_for_service()
logging.info(f"service now available")
`;

export const INIT_PLAY_AUDIO_FROM_FILE_CLIENT = `
play_audio_from_file_client = node.create_client(
    PlayAudioFromFile,
    'play_audio_from_file'
)

logging.info(f"waiting for 'play_audio_from_file' service to become available...")
play_audio_from_file_client.wait_for_service()
logging.info(f"service now available")
`;

export const INIT_SET_VOLUME_CLIENT = `
set_volume_client = node.create_client(
    SetVolume,
    'set_volume'
)

logging.info(f"waiting for 'set_volume' service to become available...")
set_volume_client.wait_for_service()
logging.info(f"service now available")
`;

// motor

export const INIT_APPLY_JOINT_TRASJECTORY_CLIENT = `
apply_joint_trajectory_client = node.create_client(
    ApplyJointTrajectory,
    'apply_joint_trajectory'
)

logging.info(f"waiting for 'apply_joint_trajectory' service to become available...")
apply_joint_trajectory_client.wait_for_service()
logging.info(f"service now available")
`;

export const INIT_GET_JOINT_POSITION_CLIENT = `
get_joint_position_client = node.create_client(
    GetJointPosition,
    'get_joint_position'
)

logging.info(f"waiting for 'get_joint_position' service to become available...")
get_joint_position_client.wait_for_service()
logging.info(f"service now available")
`;

// set solid state relay

export const INIT_SET_SOLID_STATE_RELAY_STATE_CLIENT = `
set_solid_state_relay_state_client = node.create_client(
    SetSolidStateRelay,
    'set_solid_state_relay_state'
)

logging.info(f"waiting for 'set_solid_state_relay_state' service to become available...")
set_solid_state_relay_state_client.wait_for_service()
logging.info(f"service now available")
`;

export const IMPORT_TF_BUTTON_SERVICES =
    "from button_service.srv import ReadButton";

export const IMPORT_TF_BUTTON_BLOCKLY_CLIENT =
    "from button_service_node_pkg import blockly_client";

export const INIT_VISION_PROMPT_CLIENT = `
vision_prompt_client = node.create_client(
    VisionPrompt,
    'vision_prompt'
)

logging.info("waiting for 'vision_prompt' service to become available...")
vision_prompt_client.wait_for_service()
logging.info("vision_prompt service now available")
`;

export const INIT_TF_BUTTON_CLIENTS = `
tf_button_read_client = node.create_client(
    ReadButton,
    '/tf_button/read'
)

logging.info("waiting for '/tf_button/read' service to become available...")
tf_button_read_client.wait_for_service()

logging.info("Tinkerforge button services now available")
`;
