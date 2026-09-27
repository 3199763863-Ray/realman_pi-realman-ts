from __future__ import annotations

import copy
from dataclasses import FrozenInstanceError
import math
from pathlib import Path

import pytest
import yaml

from pika_realman_replay.config import load_config


ROOT = Path(__file__).resolve().parents[1]


def _config_data() -> dict[str, object]:
    return yaml.safe_load((ROOT / "config/replay.yaml").read_text(encoding="utf-8"))


def _write_config(tmp_path: Path, data: object) -> Path:
    path = tmp_path / "replay.yaml"
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return path


def test_checked_in_config_defines_two_identity_base_bridges():
    """Catches checked-in configuration drift from the verified ROS contract."""
    config = load_config(ROOT / "config/replay.yaml")

    assert set(config.arms) == {"l", "r"}
    assert config.arms["l"].recorded_frame == "l/base_link"
    assert config.arms["l"].replay_work.frame_id == "l/work/pikabase"
    assert config.arms["r"].replay_work.frame_id == "r/work/pikabase"
    assert config.arms["l"].restore_work.name == "cell"
    assert config.max_linear_speed_mps == 1.0
    assert config.max_angular_speed_radps == 0.25
    assert config.default_replay_grippers is True


def test_loaded_config_is_immutable():
    """Catches later replay components mutating the shared safety contract."""
    config = load_config(ROOT / "config/replay.yaml")

    with pytest.raises(TypeError):
        config.arms["l"] = config.arms["l"]  # type: ignore[index]
    with pytest.raises(FrozenInstanceError):
        config.max_linear_speed_mps = 2.0  # type: ignore[misc]


@pytest.mark.parametrize(
    ("location", "key"),
    [
        ((), "unexpected"),
        (("arms",), "unexpected"),
        (("arms", "l"), "unexpected"),
        (("arms", "l", "replay_work"), "unexpected"),
    ],
)
def test_rejects_unknown_keys_at_every_yaml_level(
    tmp_path: Path, location: tuple[str, ...], key: str
):
    """Catches silently accepted YAML settings that bypass the reviewed contract."""
    data = copy.deepcopy(_config_data())
    target = data
    for part in location:
        target = target[part]  # type: ignore[index]
    target[key] = "value"  # type: ignore[index]

    with pytest.raises(ValueError, match="unknown key"):
        load_config(_write_config(tmp_path, data))


def test_rejects_duplicate_command_topics(tmp_path: Path):
    """Catches both arms publishing to one ROS command topic."""
    data = _config_data()
    data["arms"]["r"]["velocity_topic"] = data["arms"]["l"]["velocity_topic"]  # type: ignore[index]

    with pytest.raises(ValueError, match="duplicate"):
        load_config(_write_config(tmp_path, data))


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("xyz_m", [0.001, 0.0, 0.0]),
        ("quaternion_wxyz", [0.0, 1.0, 0.0, 0.0]),
    ],
)
def test_rejects_nonidentity_replay_transform(tmp_path: Path, field: str, value: list[float]):
    """Catches a replay frame that would alter recorded BASE velocity vectors."""
    data = _config_data()
    data["arms"]["l"]["replay_work"][field] = value  # type: ignore[index]

    with pytest.raises(ValueError, match="identity"):
        load_config(_write_config(tmp_path, data))


@pytest.mark.parametrize(
    "arms",
    [
        {"l"},
        {"l", "r", "m"},
    ],
)
def test_rejects_any_arm_set_other_than_left_and_right(tmp_path: Path, arms: set[str]):
    """Catches replay configuration that includes an unsupported or missing arm."""
    data = _config_data()
    data["arms"] = {arm: data["arms"][arm] for arm in arms if arm in data["arms"]}  # type: ignore[index]
    if "m" in arms:
        data["arms"]["m"] = copy.deepcopy(data["arms"]["l"])  # type: ignore[index]

    with pytest.raises(ValueError, match="exactly"):
        load_config(_write_config(tmp_path, data))


@pytest.mark.parametrize(
    ("arm", "field", "value"),
    [
        ("l", "recorded_frame", "r/base_link"),
        ("r", "replay_work", "l/work/pikabase"),
        ("l", "restore_work", "l/work/pikabase"),
    ],
)
def test_rejects_invalid_arm_frame_ids(
    tmp_path: Path, arm: str, field: str, value: str
):
    """Catches commands or restoration being routed through another arm's frame."""
    data = _config_data()
    if field.endswith("_work"):
        data["arms"][arm][field]["frame_id"] = value  # type: ignore[index]
    else:
        data["arms"][arm][field] = value  # type: ignore[index]

    with pytest.raises(ValueError, match="frame"):
        load_config(_write_config(tmp_path, data))


@pytest.mark.parametrize("field", ["preflight_timeout_sec", "cleanup_timeout_sec"])
def test_rejects_nonpositive_timeouts(tmp_path: Path, field: str):
    """Catches an unbounded or immediate safety lifecycle timeout."""
    data = _config_data()
    data[field] = 0

    with pytest.raises(ValueError, match="positive"):
        load_config(_write_config(tmp_path, data))


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("max_linear_speed_mps", 0),
        ("max_angular_speed_radps", -1.0),
        ("coordinate_linear_tolerance_m", math.inf),
        ("coordinate_angular_tolerance_rad", math.nan),
        ("watchdog_ms", True),
    ],
)
def test_rejects_invalid_numeric_limits(tmp_path: Path, field: str, value: object):
    """Catches nonfinite, boolean, or unsafe numeric replay limits."""
    data = _config_data()
    data[field] = value

    with pytest.raises(ValueError):
        load_config(_write_config(tmp_path, data))


def test_rejects_restore_frame_named_pikabase(tmp_path: Path):
    """Catches cleanup restoring the replay frame instead of the normal cell frame."""
    data = _config_data()
    data["arms"]["r"]["restore_work"]["name"] = "pikabase"  # type: ignore[index]

    with pytest.raises(ValueError, match="cell"):
        load_config(_write_config(tmp_path, data))
