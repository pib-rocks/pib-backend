"""Flask CLI commands.

Docker Compose runs ``seed_db`` when the API container starts. A selected hardware
variant without an implemented profile therefore fails startup loudly instead of
silently seeding hardware for a different robot.
"""

import logging
import sqlite3
from datetime import datetime, timezone
from pathlib import Path

import click
from sqlalchemy import inspect
from sqlalchemy.engine import URL, make_url

from app.app import db, app
from model.assistant_model import AssistantModel
from model.provider_model import Provider, RegistryModel
from provider_registry import (
    DEFAULT_PROVIDER_API_NAME,
    active_api_names,
    active_entries,
    capabilities_for,
)
from provider_probes import probe_for
from service.provider_service import attach_registry_models, sync_shared_capabilities
from model.controller_model import Controller
from model.camera_settings_model import CameraSettings
from model.chat_message_model import ChatMessage
from model.chat_model import Chat
from model.motor_model import Motor
from model.personality_model import Personality
from model.program_model import Program
from model.pose_model import Pose
from model.motor_position_model import MotorPosition
from seed_profiles import (
    HardwareProfile,
    UnknownHardwareVariantError,
    get_profile,
    resolve_variant_and_source,
)
from service.system_property_service import (
    ALLOWED_HARDWARE_VARIANTS,
    HARDWARE_VARIANT_KEY,
    SOFTWARE_VERSION_KEY,
    get_property,
    set_property,
)
from service.version_service import read_app_version
from default_pose_constants import (
    CALIBRATION_POSITIONS,
    STARTUP_POSE_NAME,
    CALIBRATION_POSE_NAME,
    startup_positions_for,
)
from model.button_program_model import ButtonProgram
from model.smart_home_device_model import SmartHomeDevice  # noqa: F401
from service.joint_service import JointCatalogueError, seed_joint_data
from service.microphone_array_service import seed_desired_state

logger = logging.getLogger(__name__)

# program_number of the Cerebra toggle program that earlier seeds created and
# bound to the third LED button. Its only block type no longer exists, so a
# program built from it can never compile again.
LEGACY_CEREBRA_TOGGLE_PROGRAM_NUMBER = "c3r3br4-f-u-l-l-s-c-r-e-e-n-001"
CEREBRA_FULLSCREEN_PROGRAM_NUMBER = "c3r3br4-f-u-l-l-s-c-r-e-e-n-002"
CEREBRA_FULLSCREEN_PROGRAM_NAME = "cerebra_fullscreen"


@app.cli.command("seed_db")
def seed_db() -> None:
    if not _is_empty_db():
        _unbind_legacy_cerebra_toggle_program()
        _ensure_cerebra_fullscreen_button_program()
        _reconcile_model_catalogue()
        _backfill_motors_for_motorless_seed()
        # A database seeded before a variant joined the joint model has no binding
        # rows for it, and that robot's motors reject every joint command. The seed
        # restores the release data and keeps a calibration the robot measured. A
        # JointCatalogueError is left to propagate: a broken release has to fail the
        # start loudly instead of leaving the robot without joints.
        seed_joint_data(db.session)
        db.session.commit()
        print("Seeding database failed - database already contains data.")
        return
    variant, source = resolve_variant_and_source()
    profile = get_profile(variant)
    print(
        f"Seeding hardware variant {variant!r} using profile "
        f"{profile.description!r}."
    )
    _create_controller_data(profile)
    _create_camera_data()
    _create_program_data()
    _create_chat_data_and_assistant()
    _create_default_poses(profile)
    _create_button_program_data(profile)
    set_property(HARDWARE_VARIANT_KEY, variant, source)
    seed_desired_state(profile)
    seed_joint_data(db.session)
    db.session.commit()
    print("Seeded the database with default data.")


@app.cli.command("seed_hardware")
@click.option(
    "--variant",
    required=True,
    type=click.Choice(ALLOWED_HARDWARE_VARIANTS, case_sensitive=True),
)
@click.option("--force", is_flag=True)
def seed_hardware(variant: str, force: bool) -> None:
    """Deliberately replace the hardware layout on an existing machine."""
    try:
        profile = get_profile(variant)
    except UnknownHardwareVariantError as error:
        raise click.ClickException(str(error)) from error

    if not force:
        raise click.ClickException(
            "Refusing to rebuild hardware without --force. No changes were made."
        )

    # refuse a database that cannot be backed up before asking the operator to confirm
    _file_backed_sqlite_url()

    try:
        confirmation = input(
            f"Type the hardware variant name {variant!r} exactly to continue: "
        )
    except EOFError:
        confirmation = ""
    if confirmation != variant:
        raise click.ClickException("Confirmation did not match. No changes were made.")

    backup_path = _backup_sqlite_database()
    click.echo(f"Database backup: {backup_path}")

    protected_before = _protected_counts()
    try:
        controller_stats = _upsert_controllers(profile)
        motor_stats, warnings = _upsert_motors(profile)
        _rebuild_button_programs(profile)
        _delete_obsolete_controllers(profile, controller_stats)
        set_property(HARDWARE_VARIANT_KEY, variant, "command")
        joint_stats = seed_joint_data(db.session)

        protected_after = _protected_counts()
        orphaned_motor_names = _orphaned_motor_position_names()
        if orphaned_motor_names:
            warnings.append(
                "motor_position rows reference missing motors: "
                + ", ".join(orphaned_motor_names)
            )
        db.session.commit()
    except JointCatalogueError as error:
        db.session.rollback()
        raise click.ClickException(str(error)) from error
    except Exception:
        db.session.rollback()
        raise

    for warning in warnings:
        click.echo(f"WARNING: {warning}")
    click.echo(f"Hardware variant: {variant}")
    click.echo(f"Profile: {profile.description}")
    click.echo(
        "Controllers: "
        f"{controller_stats['created']} created, "
        f"{controller_stats['updated']} updated, "
        f"{controller_stats['deleted']} deleted"
    )
    click.echo(
        "Motors: "
        f"{motor_stats['created']} created, "
        f"{motor_stats['updated']} updated, "
        f"{motor_stats['deleted']} deleted"
    )
    click.echo(
        "Joints: "
        f"{joint_stats['definitions']['created']} definitions created, "
        f"{joint_stats['bindings']['created']} bindings created, "
        f"{joint_stats['calibrations']['created']} calibrations created"
    )
    click.echo(f"Backup: {backup_path}")
    click.echo(
        "Protected counts unchanged: "
        + ", ".join(
            f"{name}={'yes' if protected_before[name] == protected_after[name] else 'NO'}"
            for name in protected_before
        )
    )


@app.cli.command("seed_joints")
def seed_joints() -> None:
    """Seed the joint definition, the variant bindings and missing calibrations.

    Safe to run on an existing database: the definition and the binding are
    restored from the release, a calibration this robot already measured is left
    untouched.
    """
    try:
        stats = seed_joint_data(db.session)
        db.session.commit()
    except JointCatalogueError as error:
        db.session.rollback()
        raise click.ClickException(str(error)) from error
    except Exception:
        db.session.rollback()
        raise

    click.echo(
        "Joint definitions: "
        f"{stats['definitions']['created']} created, "
        f"{stats['definitions']['updated']} updated"
    )
    click.echo(
        "Variant bindings: "
        f"{stats['bindings']['created']} created, "
        f"{stats['bindings']['updated']} updated"
    )
    click.echo(
        "Joint calibrations: "
        f"{stats['calibrations']['created']} created, "
        f"{stats['calibrations']['preserved']} preserved"
    )


def _file_backed_sqlite_url(database_url: URL | None = None) -> URL:
    """Return the URL of the SQLite database this command will modify.

    The path is taken from the engine that is actually in use instead of the configured URL: the two
    can diverge and the backup has to copy the database that is really about to change.
    """
    url = make_url(str(db.engine.url)) if database_url is None else database_url
    if url.get_backend_name() != "sqlite":
        raise click.ClickException(
            "seed_hardware requires a file-backed SQLite database; "
            f"configured URL uses {url.get_backend_name()!r}."
        )
    if not url.database or url.database == ":memory:":
        raise click.ClickException(
            "seed_hardware requires a file-backed SQLite database; "
            "in-memory SQLite cannot be backed up."
        )
    return url


def _backup_sqlite_database(database_url: URL | None = None) -> Path:
    database_url = _file_backed_sqlite_url(database_url)

    database_path = Path(database_url.database).expanduser().resolve()
    if not database_path.is_file():
        raise click.ClickException(
            f"SQLite database file does not exist: {database_path}"
        )

    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    backup_path = Path(f"{database_path}.bak-{timestamp}")
    try:
        with (
            sqlite3.connect(database_path) as source,
            sqlite3.connect(backup_path) as destination,
        ):
            source.backup(destination)
    except (OSError, sqlite3.Error) as error:
        backup_path.unlink(missing_ok=True)
        raise click.ClickException(
            f"Could not back up SQLite database: {error}"
        ) from error
    return backup_path


def _protected_counts() -> dict[str, int]:
    return {
        "pose": Pose.query.count(),
        "program": Program.query.count(),
        "chat": Chat.query.count(),
    }


def _upsert_controllers(profile: HardwareProfile) -> dict[str, int]:
    stats = {"created": 0, "updated": 0, "deleted": 0}
    for entry in profile.controllers:
        controller = Controller.query.filter_by(number=entry.number).one_or_none()
        if controller is None:
            controller = Controller(
                number=entry.number,
                kind=entry.kind,
                device_type=entry.device_type,
                supply_voltage=entry.supply_voltage,
                address=entry.address,
            )
            db.session.add(controller)
            stats["created"] += 1
        else:
            controller.kind = entry.kind
            controller.device_type = entry.device_type
            controller.supply_voltage = entry.supply_voltage
            stats["updated"] += 1
    db.session.flush()
    return stats


def _upsert_motors(
    profile: HardwareProfile,
) -> tuple[dict[str, int], list[str]]:
    stats = {"created": 0, "updated": 0, "deleted": 0}
    warnings: list[str] = []
    controllers = {
        controller.number: controller
        for controller in Controller.query.filter(
            Controller.number.in_(
                {number for number, _channel in profile.motor_mapping.values()}
            )
        ).all()
    }

    for motor_name, (controller_number, channel) in profile.motor_mapping.items():
        motor = Motor.query.filter_by(name=motor_name).one_or_none()
        if motor is None:
            settings = dict(profile.motor_parameter_defaults)
            settings.update(profile.motor_parameter_deviations.get(motor_name, {}))
            motor = Motor(name=motor_name, **settings)
            db.session.add(motor)
            stats["created"] += 1
        else:
            stats["updated"] += 1
        motor.controller = controllers[controller_number]
        motor.channel = channel

    # A profile that declares no motors (a variant whose bus channels are not
    # known yet) must not read as "delete every motor": `~Motor.name.in_(())`
    # matches all of them.
    obsolete_motors = (
        Motor.query.filter(~Motor.name.in_(tuple(profile.motor_mapping))).all()
        if profile.motor_mapping
        else []
    )
    obsolete_names = [motor.name for motor in obsolete_motors]
    if obsolete_names:
        referenced_names = [
            name
            for (name,) in db.session.query(MotorPosition.motor_name)
            .filter(MotorPosition.motor_name.in_(obsolete_names))
            .distinct()
            .order_by(MotorPosition.motor_name)
            .all()
        ]
        if referenced_names:
            warnings.append(
                "deleting motors still referenced by pose positions: "
                + ", ".join(referenced_names)
            )
        for motor in obsolete_motors:
            db.session.delete(motor)
        stats["deleted"] = len(obsolete_motors)

    db.session.flush()
    return stats, warnings


def _unbind_legacy_cerebra_toggle_program() -> None:
    """Clear button mappings that point at the removed Cerebra toggle program.

    Runs on every start of an already seeded database. The program row itself
    is left alone; only the button binding is cleared so a press no longer
    fails to compile. The button has to be assigned again by the user.
    """
    program = Program.query.filter_by(
        program_number=LEGACY_CEREBRA_TOGGLE_PROGRAM_NUMBER
    ).first()
    if program is None:
        return
    unbound = ButtonProgram.query.filter_by(program_id=program.id).update(
        {ButtonProgram.program_id: None}, synchronize_session=False
    )
    if unbound:
        db.session.commit()
        print(
            f"Unbound {unbound} button(s) from the removed Cerebra toggle program "
            f"{program.name!r}."
        )


def _write_seeded_program_python(program_number: str, code_python: str) -> None:
    code_dir = app.config.get("PYTHON_CODE_DIR")
    if not code_dir:
        return
    try:
        Path(code_dir).mkdir(parents=True, exist_ok=True)
        path = Path(code_dir) / f"{program_number}.py"
        if not path.exists():
            path.write_text(code_python, encoding="utf-8")
    except Exception:
        pass


def _ensure_cerebra_fullscreen_button_program() -> None:
    """Ensure the default cerebra_fullscreen program exists and is bound to Button 1 when unassigned."""
    program = Program.query.filter_by(
        program_number=CEREBRA_FULLSCREEN_PROGRAM_NUMBER
    ).first()
    created = False
    if program is None:
        program = Program(
            name=CEREBRA_FULLSCREEN_PROGRAM_NAME,
            code_visual=_get_cerebra_fullscreen_program_visual(),
            program_number=CEREBRA_FULLSCREEN_PROGRAM_NUMBER,
        )
        db.session.add(program)
        db.session.flush()
        created = True
    _write_seeded_program_python(
        CEREBRA_FULLSCREEN_PROGRAM_NUMBER, _get_cerebra_fullscreen_program_python()
    )
    first_button = ButtonProgram.query.order_by(ButtonProgram.id).first()
    if first_button is not None and first_button.program_id is None and created:
        first_button.program_id = program.id
        db.session.commit()
    elif created:
        db.session.commit()


def _reconcile_model_catalogue() -> None:
    """Make the model rows of an already seeded database match the catalogue.

    Runs on every start of an already seeded database. Rows whose chat id is
    not in the catalogue are deleted from registry_model and assistant_model.
    A provider with no model left is deleted with them. A personality that
    pointed at such a row keeps its provider_ref, so it is reported as needing
    a new model; only the foreign key is cleared. Nothing is rewritten onto a
    different model. Catalogue models without a row are added, and the
    catalogue default becomes the only default model.
    """
    kept = active_api_names()
    removed_models = AssistantModel.query.filter(
        ~AssistantModel.api_name.in_(kept)
    ).all()
    removed_ids = [model.id for model in removed_models]
    if removed_ids:
        Personality.query.filter(
            Personality.assistant_model_id.in_(removed_ids)
        ).update({Personality.assistant_model_id: None}, synchronize_session=False)
    removed_registry = RegistryModel.query.filter(
        ~RegistryModel.api_name.in_(kept)
    ).all()
    for row in removed_registry + removed_models:
        db.session.delete(row)
    db.session.flush()
    still_used = {
        provider_id
        for (provider_id,) in db.session.query(RegistryModel.provider_id).distinct()
    }
    for provider in Provider.query.all():
        if provider.id not in still_used:
            db.session.delete(provider)
    db.session.flush()

    present = {model.api_name for model in AssistantModel.query.all()}
    added = _catalogue_models(present)
    db.session.add_all(added)
    db.session.flush()
    attach_registry_models(added)
    _align_existing_catalogue_rows()
    for provider in Provider.query.all():
        sync_shared_capabilities(provider)
        _refresh_probe_wiring(provider)
    db.session.flush()

    default_row = RegistryModel.query.filter_by(
        api_name=DEFAULT_PROVIDER_API_NAME
    ).one()
    if not default_row.is_default:
        RegistryModel.query.filter(RegistryModel.is_default.is_(True)).update(
            {RegistryModel.is_default: False}, synchronize_session=False
        )
        db.session.flush()
        default_row.is_default = True
    db.session.commit()

    removed_names = sorted({row.api_name for row in removed_registry + removed_models})
    if removed_names:
        print(
            "Removed model rows that are not in the catalogue: "
            + ", ".join(removed_names)
            + "."
        )
    if added:
        print(
            "Added catalogue models: "
            + ", ".join(model.api_name for model in added)
            + "."
        )


def _refresh_probe_wiring(provider: Provider) -> None:
    """Keep the stored probe wiring in step with this build's catalogue (PC-116).

    Runs on every start of an already seeded database, next to
    ``sync_shared_capabilities``. A stored probe is rewritten from
    ``provider_probes`` when this build knows the account, so an installation
    that was seeded by an older image gains the wiring without a manual step. A
    provider this build knows nothing about keeps whatever it had: an empty
    value is reported as unknown by the health probe, never as red.
    """
    wiring = probe_for(provider.name)
    if wiring:
        provider.probe = wiring


def _align_existing_catalogue_rows() -> None:
    """Copy catalogue flags onto rows that already exist and drop a hidden pin.

    A live model is its own row. A chat model must not keep another id in
    live_model, and its live flag must match the catalogue.
    """
    for entry in active_entries():
        row = RegistryModel.query.filter_by(api_name=entry.api_name).one_or_none()
        if row is None:
            continue
        row.visual_name = entry.visual_name
        row.has_image_support = entry.images
        row.capabilities = capabilities_for(entry.api_name, entry.images)
        row.live_model = None
        row.live_model_checked_on = None
        assistant = AssistantModel.query.filter_by(
            api_name=entry.api_name
        ).one_or_none()
        if assistant is None:
            continue
        assistant.visual_name = entry.visual_name
        assistant.has_image_support = entry.images


def _rebuild_button_programs(profile: HardwareProfile) -> None:
    ButtonProgram.query.delete(synchronize_session=False)
    db.session.flush()

    cerebra_prog = Program.query.filter_by(
        program_number=CEREBRA_FULLSCREEN_PROGRAM_NUMBER
    ).first()
    prog_id = cerebra_prog.id if cerebra_prog else None
    controllers = {
        controller.number: controller
        for controller in Controller.query.filter(
            Controller.number.in_(profile.rgb_button_controller_ids)
        ).all()
    }
    first, second, third = profile.rgb_button_controller_ids
    db.session.add_all(
        [
            ButtonProgram(controller_id=controllers[first].id, program_id=prog_id),
            ButtonProgram(controller_id=controllers[second].id, program_id=None),
            ButtonProgram(controller_id=controllers[third].id, program_id=None),
        ]
    )
    db.session.flush()


def _delete_obsolete_controllers(
    profile: HardwareProfile, stats: dict[str, int]
) -> None:
    profile_numbers = tuple(controller.number for controller in profile.controllers)
    obsolete_controllers = Controller.query.filter(
        ~Controller.number.in_(profile_numbers)
    ).all()
    for controller in obsolete_controllers:
        motor_count = Motor.query.filter_by(controller_id=controller.id).count()
        button_count = ButtonProgram.query.filter_by(
            controller_id=controller.id
        ).count()
        if motor_count or button_count:
            raise RuntimeError(
                f"Cannot delete obsolete controller {controller.number}: "
                "it is still referenced."
            )
        db.session.delete(controller)
    stats["deleted"] = len(obsolete_controllers)
    db.session.flush()


def _orphaned_motor_position_names() -> list[str]:
    return [
        name
        for (name,) in db.session.query(MotorPosition.motor_name)
        .outerjoin(Motor, Motor.name == MotorPosition.motor_name)
        .filter(Motor.id.is_(None))
        .distinct()
        .order_by(MotorPosition.motor_name)
        .all()
    ]


@app.cli.command("reconcile_system_properties")
def reconcile_system_properties() -> None:
    """Mirror runtime facts while preserving an explicitly sourced DB variant."""
    set_property(SOFTWARE_VERSION_KEY, read_app_version(), "file")
    resolved_variant, resolved_source = resolve_variant_and_source()
    stored = get_property(HARDWARE_VARIANT_KEY)

    if stored is None:
        set_property(HARDWARE_VARIANT_KEY, resolved_variant, resolved_source)
    elif stored.value != resolved_variant and stored.source == "default":
        logger.info(
            "Updating default hardware variant from %s to %s (source: %s)",
            stored.value,
            resolved_variant,
            resolved_source,
        )
        set_property(HARDWARE_VARIANT_KEY, resolved_variant, resolved_source)
    elif stored.value != resolved_variant:
        logger.warning(
            "Resolved hardware variant %s (source: %s) differs from stored "
            "variant %s (source: %s); keeping the database value",
            resolved_variant,
            resolved_source,
            stored.value,
            stored.source,
        )
    db.session.commit()


def _is_empty_db() -> bool:
    inspector = inspect(db.engine)

    for table in inspector.get_table_names():
        if table in ("alembic_version", "system_property"):
            continue
        table_class = db.Model.metadata.tables.get(table)
        if table_class is not None:
            count = db.session.query(table_class).count()
            if count > 0:
                return False
    return True


def _create_controller_data(profile: HardwareProfile) -> None:
    controllers = [
        Controller(
            id=controller.number,
            number=controller.number,
            kind=controller.kind,
            device_type=controller.device_type,
            supply_voltage=controller.supply_voltage,
            address=controller.address,
        )
        for controller in profile.controllers
    ]
    db.session.add_all(controllers)
    db.session.flush()

    for motor_name, (controller_number, channel) in profile.motor_mapping.items():
        motor_settings = dict(profile.motor_parameter_defaults)
        motor_settings.update(profile.motor_parameter_deviations.get(motor_name, {}))
        motor = Motor(name=motor_name, **motor_settings)

        db.session.add(motor)
        db.session.flush()

        motor.controller = next(
            controller
            for controller in controllers
            if controller.number == controller_number
        )
        motor.channel = channel
        db.session.flush()


def _create_button_program_data(profile: HardwareProfile) -> None:
    cerebra_prog = Program.query.filter_by(
        program_number=CEREBRA_FULLSCREEN_PROGRAM_NUMBER
    ).first()
    prog_id = cerebra_prog.id if cerebra_prog else None
    first_controller, second_controller, third_controller = (
        profile.rgb_button_controller_ids
    )
    button_program1 = ButtonProgram(controller_id=first_controller, program_id=prog_id)
    button_program2 = ButtonProgram(controller_id=second_controller, program_id=None)
    button_program3 = ButtonProgram(controller_id=third_controller, program_id=None)
    db.session.add_all([button_program1, button_program2, button_program3])
    db.session.flush()


def _create_camera_data() -> None:
    camera_settings = CameraSettings(
        resolution="SD", refresh_rate=0.1, quality_factor=80, res_x=640, res_y=480
    )
    db.session.add(camera_settings)
    db.session.flush()


def _create_program_data() -> None:
    program = Program(
        name="hello_world",
        code_visual=_get_example_program(),
        program_number="e1d46e2a-935e-4e2b-b2f9-0856af4257c5",
    )
    cerebra_program = Program(
        name=CEREBRA_FULLSCREEN_PROGRAM_NAME,
        code_visual=_get_cerebra_fullscreen_program_visual(),
        program_number=CEREBRA_FULLSCREEN_PROGRAM_NUMBER,
    )
    db.session.add_all([program, cerebra_program])
    db.session.flush()
    _write_seeded_program_python(
        CEREBRA_FULLSCREEN_PROGRAM_NUMBER, _get_cerebra_fullscreen_program_python()
    )


def _catalogue_models(already: set[str]) -> list[AssistantModel]:
    """One assistant row per active catalogue line that has no row yet.

    Unconfirmed lines have no row until an identifier is confirmed.
    """
    added: list[AssistantModel] = []
    for entry in active_entries():
        if entry.api_name in already:
            continue
        added.append(
            AssistantModel(
                visual_name=entry.visual_name,
                api_name=entry.api_name,
                has_image_support=entry.images,
            )
        )
        already.add(entry.api_name)
    return added


def _create_chat_data_and_assistant() -> None:
    models = _catalogue_models(set())
    db.session.add_all(models)
    db.session.flush()
    attach_registry_models(models)
    db.session.flush()

    # The example personalities ship on the default route, pib.Cloud.
    pib_cloud = next(
        model for model in models if model.api_name == DEFAULT_PROVIDER_API_NAME
    )
    p_eva = Personality(
        name="Eva",
        personality_id="8f73b580-927e-41c2-98ac-e5df070e7288",
        gender="Female",
        pause_threshold=0.8,
        message_history=5,
        assistant_model_id=pib_cloud.id,
        provider_ref=str(pib_cloud.id),
        stt_engine="local_whisper",
    )
    p_thomas = Personality(
        name="Thomas",
        personality_id="8b310f95-92cd-4512-b42a-d3fe29c4bb8a",
        gender="Male",
        pause_threshold=1.0,
        message_history=15,
        assistant_model_id=pib_cloud.id,
        provider_ref=str(pib_cloud.id),
        stt_engine="local_whisper",
    )
    db.session.add_all([p_eva, p_thomas])
    db.session.flush()

    c1 = Chat(
        chat_id="b4f01552-0c09-401c-8fde-fda753fb0261",
        topic="Nuernberg",
        personality_id="8f73b580-927e-41c2-98ac-e5df070e7288",
    )
    c2 = Chat(
        chat_id="ee3e80f9-c8f7-48c2-9f15-449ba9bbe4ab",
        topic="Home-Office",
        personality_id="8b310f95-92cd-4512-b42a-d3fe29c4bb8a",
    )
    db.session.add_all([c1, c2])
    db.session.flush()

    m1 = ChatMessage(
        message_id="539ed3e6-9e3d-11ee-8c90-0242ac120002",
        is_user=True,
        content="hello pib!",
        chat_id="b4f01552-0c09-401c-8fde-fda753fb0261",
    )
    m2 = ChatMessage(
        message_id="0a080706-9e3e-11ee-8c90-0242ac120002",
        is_user=False,
        content="hello user!",
        chat_id="b4f01552-0c09-401c-8fde-fda753fb0261",
    )
    db.session.add_all([m1, m2])
    db.session.flush()


def _backfill_motors_for_motorless_seed() -> None:
    """Populate motors and default pose positions for an earlier motorless seed (PC-125).

    ``pib5advanced`` originally seeded with an empty ``motor_mapping`` (PC-121).
    When such a database starts on a build whose profile declares motors, create
    the motor rows and missing default pose positions once without touching any
    stored controller addresses, and align existing ``pib5advanced`` motor
    controller/channel pairs with the profile.
    """
    stored = get_property(HARDWARE_VARIANT_KEY)
    variant = stored.value if stored is not None else resolve_variant_and_source()[0]
    try:
        profile = get_profile(variant)
    except UnknownHardwareVariantError:
        return
    if not profile.motor_mapping:
        return

    if Motor.query.count() > 0:
        if variant == "pib5advanced":
            controllers = {
                c.number: c
                for c in Controller.query.filter(
                    Controller.number.in_(
                        {num for num, _ch in profile.motor_mapping.values()}
                    )
                ).all()
            }
            changed = False
            for motor_name, (ctrl_num, channel) in profile.motor_mapping.items():
                motor = Motor.query.filter_by(name=motor_name).one_or_none()
                target_ctrl = controllers.get(ctrl_num)
                if motor is not None and target_ctrl is not None:
                    if (
                        motor.controller_id != target_ctrl.id
                        or motor.channel != channel
                    ):
                        motor.controller = target_ctrl
                        motor.channel = channel
                        changed = True

            _LEGACY_STARTUP_SHOULDER_POSITIONS = {-6800, 8900, -7000, -9000}
            startup_pose = Pose.query.filter_by(name=STARTUP_POSE_NAME).one_or_none()
            calibration_pose = Pose.query.filter_by(
                name=CALIBRATION_POSE_NAME
            ).one_or_none()
            if startup_pose is not None and calibration_pose is not None:
                calibration_by_motor = {
                    motor_name: position
                    for motor_name, position in db.session.query(
                        MotorPosition.motor_name, MotorPosition.position
                    ).filter_by(pose_id=calibration_pose.id)
                }
                for startup_mp in MotorPosition.query.filter_by(
                    pose_id=startup_pose.id
                ):
                    cal_pos = calibration_by_motor.get(startup_mp.motor_name)
                    if (
                        cal_pos == 0
                        # Only the shoulder motors carried those legacy positions.
                        # Fingers and the other joints are not part of that
                        # migration and keep their seeded rest position.
                        and startup_mp.motor_name.startswith("shoulder_")
                        and startup_mp.position in _LEGACY_STARTUP_SHOULDER_POSITIONS
                    ):
                        startup_mp.position = cal_pos
                        changed = True

            if changed:
                db.session.commit()
        return

    _upsert_motors(profile)
    for pose_name, defaults in (
        (STARTUP_POSE_NAME, startup_positions_for(variant)),
        (CALIBRATION_POSE_NAME, CALIBRATION_POSITIONS),
    ):
        pose = Pose.query.filter_by(name=pose_name).first()
        if pose is None:
            continue
        existing = {
            name
            for (name,) in db.session.query(MotorPosition.motor_name).filter_by(
                pose_id=pose.id
            )
        }
        for motor_name in profile.motor_mapping:
            if motor_name not in existing:
                db.session.add(
                    MotorPosition(
                        position=defaults.get(motor_name, 0),
                        motor_name=motor_name,
                        pose_id=pose.id,
                    )
                )
    db.session.commit()


def _create_default_poses(profile: HardwareProfile) -> None:
    startup_pose = Pose(name=STARTUP_POSE_NAME, deletable=False)
    calibration_pose = Pose(name=CALIBRATION_POSE_NAME, deletable=False)

    db.session.add_all([startup_pose, calibration_pose])
    db.session.flush()

    seeded_startup_positions = startup_positions_for(profile.variant)
    startup_positions = [
        MotorPosition(
            position=seeded_startup_positions.get(motor_name, 0),
            motor_name=motor_name,
            pose_id=startup_pose.id,
        )
        for motor_name in profile.motor_mapping
    ]

    calibration_positions = [
        MotorPosition(
            position=CALIBRATION_POSITIONS.get(motor_name, 0),
            motor_name=motor_name,
            pose_id=calibration_pose.id,
        )
        for motor_name in profile.motor_mapping
    ]

    db.session.add_all(startup_positions + calibration_positions)
    db.session.commit()


def _get_example_program() -> str:
    return """{"blocks":{"languageVersion":0,"blocks":[{"type":"text_print","id":"QWplsQn`*28S!rmDws$4","x":315,"y":279,"inputs":{"TEXT":{"shadow":{"type":"text","id":"`{AWS~jvKQo-ve^M@z-(","fields":{"TEXT":"hello world"}}}}}]}}"""


def _get_cerebra_fullscreen_program_visual() -> str:
    return (
        '{"blocks":{"languageVersion":0,"blocks":[{"type":"open_cerebra_fullscreen",'
        '"id":"open_cerebra","x":120,"y":80,"fields":{"URL":"http://localhost"},'
        '"next":{"block":{"type":"controls_whileUntil","id":"keep_open_loop",'
        '"fields":{"MODE":"WHILE"},"inputs":{"BOOL":{"block":{"type":"logic_boolean",'
        '"id":"keep_open_true","fields":{"BOOL":"TRUE"}}},"DO":{"block":'
        '{"type":"sleep_for_seconds","id":"keep_open_sleep","fields":{"SECONDS":1}}}},'
        '"next":{"block":{"type":"close_cerebra_fullscreen","id":"close_cerebra"}}}}}]}}'
    )


def _get_cerebra_fullscreen_program_python() -> str:
    return """import time
import signal
import sys
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

if not rclpy.ok():
    rclpy.init()

try:
    _pib_display_node
except NameError:
    _pib_display_node = rclpy.create_node("blockly_display_node")
    _pib_expression_pub = _pib_display_node.create_publisher(String, "/pib/expression", 10)
    _pib_display_text_pub = _pib_display_node.create_publisher(String, "/pib/display_text", 10)
    _pib_display_web_pub = _pib_display_node.create_publisher(String, "/pib/display_web", 10)
    _pib_display_web_hide_pub = _pib_display_node.create_publisher(String, "/pib/display_web_hide", 10)
    _pib_display_ready = False
    _pib_display_web_open = False

    def _pib_on_display_ready(msg):
        global _pib_display_ready
        if msg.data == "ready":
            _pib_display_ready = True

    _pib_ready_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    _pib_display_node.create_subscription(String, "/pib/display_ready", _pib_on_display_ready, _pib_ready_qos)

    def _pib_on_terminate(_signum, _frame):
        global _pib_display_web_open
        if _pib_display_web_open:
            _pib_display_web_open = False
            try:
                _msg = String()
                _msg.data = "hide"
                _pib_display_web_hide_pub.publish(_msg)
                deadline = time.time() + 0.25
                while time.time() < deadline:
                    rclpy.spin_once(_pib_display_node, timeout_sec=0.02)
                    time.sleep(0.01)
            except Exception:
                pass
        sys.exit(0)

    signal.signal(signal.SIGTERM, _pib_on_terminate)
    signal.signal(signal.SIGINT, _pib_on_terminate)

try:
    _pib_display_ready
except NameError:
    _pib_display_ready = False

def _pib_wait_for_subscriber(pub, label="display handler", timeout_sec=3.0):
    print(f"waiting for {label} to become available...")
    deadline = time.time() + timeout_sec
    while time.time() < deadline:
        rclpy.spin_once(_pib_display_node, timeout_sec=0.02)
        if pub.get_subscription_count() > 0:
            print(f"{label} available.")
            return True
        time.sleep(0.01)
    print(f"warning: {label} was not detected before timeout, trying anyway.")
    return False

def _pib_fix_text_encoding(value):
    try:
        return value.encode("latin1").decode("utf-8")
    except Exception:
        return value

def _pib_publish_string(pub, value, label="display"):
    global _pib_display_web_open
    if label == "text":
        value = _pib_fix_text_encoding(value)
    if label == "display web page":
        _pib_display_web_open = True
    elif label == "display web hide":
        _pib_display_web_open = False

    _pib_wait_for_subscriber(pub, label)
    _msg = String()
    _msg.data = value
    pub.publish(_msg)
    print(f"now displaying {label}: {value}")

    deadline = time.time() + 0.25
    while time.time() < deadline:
        rclpy.spin_once(_pib_display_node, timeout_sec=0.02)
        time.sleep(0.01)

_pib_publish_string(_pib_display_web_pub, "http://localhost", "display web page")
while True:
    time.sleep(1)
_pib_publish_string(_pib_display_web_hide_pub, "hide", "display web hide")
"""
