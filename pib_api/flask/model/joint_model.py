"""Joint definition, per-variant motor binding and per-robot calibration.

A joint is described once per release (``JointDefinition``), wired to a motor
per hardware variant (``VariantBinding``) and measured per robot
(``JointCalibration``). Splitting the three keeps a re-seed able to restore what
the release says while leaving what this robot measured alone.
"""

from sqlalchemy.orm import validates

from app.app import db


class JointDefinition(db.Model):
    """The release geometry of one driven joint."""

    __tablename__ = "joint_definition"

    #: Stable public key, e.g. ``elbow_left``.
    key = db.Column(db.String(64), primary_key=True)
    #: The joint name inside the robot model, e.g. ``dof_elbow_left``.
    urdf_joint = db.Column(db.String(64), nullable=False, unique=True)
    zero_rad = db.Column(db.Float, nullable=False, default=0.0)
    mechanical_min_rad = db.Column(db.Float, nullable=False)
    mechanical_max_rad = db.Column(db.Float, nullable=False)
    operational_min_rad = db.Column(db.Float, nullable=False)
    operational_max_rad = db.Column(db.Float, nullable=False)
    ratio = db.Column(db.Float, nullable=False, default=1.0)
    #: The wrist curve; null until a calibration writes one.
    curve = db.Column(db.JSON, nullable=True)


class VariantBinding(db.Model):
    """The motor that drives one joint on one hardware variant."""

    __tablename__ = "variant_binding"

    variant = db.Column(db.String(32), primary_key=True)
    joint_key = db.Column(
        db.String(64), db.ForeignKey("joint_definition.key"), primary_key=True
    )
    controller_number = db.Column(db.Integer, nullable=False)
    motor_id = db.Column(db.Integer, nullable=False)
    motor_name = db.Column(db.String(64), nullable=False)
    #: +1 or -1. A motor whose positive end is the rotation-range minimum drives
    #: the joint the other way round.
    polarity = db.Column(db.Integer, nullable=False)
    #: Nominal (null) until a per-robot measurement fills it in.
    ticks_per_rad = db.Column(db.Float, nullable=True)
    motor_soft_min_rad = db.Column(db.Float, nullable=False)
    motor_soft_max_rad = db.Column(db.Float, nullable=False)
    enabled = db.Column(db.Boolean, nullable=False, default=True)

    @validates("polarity")
    def validate_polarity(self, _key, value: int) -> int:
        if value not in (-1, 1):
            raise ValueError("polarity must be 1 or -1")
        return value


class JointCalibration(db.Model):
    """What this robot measured for one joint; never written by a re-seed."""

    __tablename__ = "joint_calibration"

    joint_key = db.Column(
        db.String(64), db.ForeignKey("joint_definition.key"), primary_key=True
    )
    direction = db.Column(db.Integer, nullable=False, default=1)
    offset_rad = db.Column(db.Float, nullable=False, default=0.0)
    curve = db.Column(db.JSON, nullable=True)
    active_cable_length_mm = db.Column(db.Float, nullable=True)
    verified = db.Column(db.Boolean, nullable=False, default=False)
    verified_at = db.Column(db.DateTime, nullable=True)
    updated_at = db.Column(db.DateTime, nullable=False)

    @validates("direction")
    def validate_direction(self, _key, value: int) -> int:
        if value not in (-1, 1):
            raise ValueError("direction must be 1 or -1")
        return value
