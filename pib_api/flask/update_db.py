from app.app import db, app
from default_pose_constants import (
    CALIBRATION_POSITIONS,
    STARTUP_POSE_NAME,
    CALIBRATION_POSE_NAME,
    startup_positions_for,
)
from model.motor_position_model import MotorPosition
from model.pose_model import Pose
from model.util import generate_uuid
from seed_profiles import resolve_variant_and_source
from service.system_property_service import HARDWARE_VARIANT_KEY, get_property_value


def _seeded_startup_positions() -> dict[str, int]:
    """The Startup/Resting seed of the variant this database runs on."""
    variant = (
        get_property_value(HARDWARE_VARIANT_KEY) or resolve_variant_and_source()[0]
    )
    return startup_positions_for(variant)


def update_db():
    """Ensure required default poses exist with correct motor positions.

    Creates poses if they don't exist. For Calibration pose, always updates
    motor positions to defaults. For Startup/Resting pose, only creates
    initial positions (preserves user modifications).
    """
    with app.app_context():
        default_poses = {
            STARTUP_POSE_NAME: _seeded_startup_positions(),
            CALIBRATION_POSE_NAME: CALIBRATION_POSITIONS,
        }
        for pose_name, motor_positions in default_poses.items():
            pose = db.session.query(Pose).filter_by(name=pose_name).first()

            if not pose:
                # Create new pose with motor positions
                pose = Pose(pose_id=generate_uuid(), name=pose_name, deletable=False)
                db.session.add(pose)
                db.session.flush()

                db.session.add_all(
                    MotorPosition(pose_id=pose.pose_id, motor_name=motor, position=pos)
                    for motor, pos in motor_positions.items()
                )
            elif pose_name == CALIBRATION_POSE_NAME:
                # Always reset Calibration pose to defaults
                db.session.query(MotorPosition).filter_by(pose_id=pose.pose_id).delete()
                db.session.add_all(
                    MotorPosition(pose_id=pose.pose_id, motor_name=motor, position=pos)
                    for motor, pos in motor_positions.items()
                )
            # else: Startup/Resting pose exists - preserve user modifications

        db.session.commit()
        print("Database updated with default poses.")


if __name__ == "__main__":
    update_db()
