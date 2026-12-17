"""remove verified and verified_at columns from joint_calibration

Revision ID: c8d4e2f1a90b
Revises: a7f3c1d92b04

Robots are calibrated during assembly, so per-joint runtime verification is
no longer required before commanding joints.
"""

import sqlalchemy as sa
from alembic import op

revision = "c8d4e2f1a90b"
down_revision = "a7f3c1d92b04"
branch_labels = None
depends_on = None


def upgrade():
    with op.batch_alter_table("joint_calibration") as batch_op:
        batch_op.drop_column("verified_at")
        batch_op.drop_column("verified")


def downgrade():
    with op.batch_alter_table("joint_calibration") as batch_op:
        batch_op.add_column(
            sa.Column("verified", sa.Boolean(), nullable=False, server_default="0")
        )
        batch_op.add_column(sa.Column("verified_at", sa.DateTime(), nullable=True))
