"""add joint definition, variant binding and joint calibration tables

Revision ID: a7f3c1d92b04
Revises: f7b2c9d41e10

The joint model describes a driven joint once per release, wires it to a motor
per hardware variant and carries what one robot measured. Every limit is stored
in radians; ``curve`` stays null until a calibration writes one.
"""

import sqlalchemy as sa
from alembic import op

revision = "a7f3c1d92b04"
down_revision = "f7b2c9d41e10"
branch_labels = None
depends_on = None


def upgrade():
    op.create_table(
        "joint_definition",
        sa.Column("key", sa.String(length=64), nullable=False),
        sa.Column("urdf_joint", sa.String(length=64), nullable=False),
        sa.Column("zero_rad", sa.Float(), nullable=False, server_default="0"),
        sa.Column("mechanical_min_rad", sa.Float(), nullable=False),
        sa.Column("mechanical_max_rad", sa.Float(), nullable=False),
        sa.Column("operational_min_rad", sa.Float(), nullable=False),
        sa.Column("operational_max_rad", sa.Float(), nullable=False),
        sa.Column("ratio", sa.Float(), nullable=False, server_default="1"),
        sa.Column("curve", sa.JSON(), nullable=True),
        sa.PrimaryKeyConstraint("key"),
        sa.UniqueConstraint("urdf_joint"),
    )
    op.create_table(
        "variant_binding",
        sa.Column("variant", sa.String(length=32), nullable=False),
        sa.Column("joint_key", sa.String(length=64), nullable=False),
        sa.Column("controller_number", sa.Integer(), nullable=False),
        sa.Column("motor_id", sa.Integer(), nullable=False),
        sa.Column("motor_name", sa.String(length=64), nullable=False),
        sa.Column("polarity", sa.Integer(), nullable=False),
        sa.Column("ticks_per_rad", sa.Float(), nullable=True),
        sa.Column("motor_soft_min_rad", sa.Float(), nullable=False),
        sa.Column("motor_soft_max_rad", sa.Float(), nullable=False),
        sa.Column("enabled", sa.Boolean(), nullable=False, server_default="1"),
        sa.ForeignKeyConstraint(["joint_key"], ["joint_definition.key"]),
        sa.PrimaryKeyConstraint("variant", "joint_key"),
    )
    op.create_table(
        "joint_calibration",
        sa.Column("joint_key", sa.String(length=64), nullable=False),
        sa.Column("direction", sa.Integer(), nullable=False, server_default="1"),
        sa.Column("offset_rad", sa.Float(), nullable=False, server_default="0"),
        sa.Column("curve", sa.JSON(), nullable=True),
        sa.Column("active_cable_length_mm", sa.Float(), nullable=True),
        sa.Column("verified", sa.Boolean(), nullable=False, server_default="0"),
        sa.Column("verified_at", sa.DateTime(), nullable=True),
        sa.Column("updated_at", sa.DateTime(), nullable=False),
        sa.ForeignKeyConstraint(["joint_key"], ["joint_definition.key"]),
        sa.PrimaryKeyConstraint("joint_key"),
    )


def downgrade():
    op.drop_table("joint_calibration")
    op.drop_table("variant_binding")
    op.drop_table("joint_definition")
