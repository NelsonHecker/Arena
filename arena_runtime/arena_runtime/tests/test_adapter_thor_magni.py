"""THOR-MAGNI importer: Scenario 3 recordings into replay scenarios with the recorded people and robot, read by the native loaders."""

from __future__ import annotations

import math
import shutil
import zipfile
from pathlib import Path

import pytest

ITEM = "120522_sc3a_r1"
NAME = "THOR-Magni_120522_SC3A_R1.csv"
FIXTURE = Path(__file__).parent / "golden" / "thor_magni_sc3a.csv"


@pytest.fixture(autouse=True)
def _gate():
    pytest.importorskip("arena_assets.importers")
    pytest.importorskip("arena_simulation_setup.shared.track")


@pytest.fixture()
def importer(tmp_path: Path):
    from arena_runtime.datasets.thor_magni import RECORDINGS, ThorMagni

    cache = tmp_path / "cache"
    (cache / RECORDINGS).mkdir(parents=True)
    shutil.copy(FIXTURE, cache / RECORDINGS / NAME)
    return ThorMagni(cache=cache)


@pytest.fixture()
def scenario(importer, tmp_path: Path) -> Path:
    return importer.import_item(ITEM, tmp_path / "worlds")


def test_items_are_the_moving_robot_recordings(importer) -> None:
    items = list(importer.items())
    assert len(items) == 16
    assert {ITEM, "180522_sc3b_r2"} <= set(items)
    with pytest.raises(KeyError, match="no THOR-MAGNI recording"):
        importer.fetch("120522_sc1a_r1")


def test_fetch_takes_the_recording_from_the_archive(tmp_path: Path) -> None:
    from arena_runtime.datasets.thor_magni import ARCHIVE, RECORDINGS, ThorMagni

    cache = tmp_path / "cache"
    cache.mkdir()
    with zipfile.ZipFile(cache / ARCHIVE, "w") as z:
        z.write(FIXTURE, f"{RECORDINGS}/{NAME}")
    assert ThorMagni(cache=cache).fetch(ITEM).read_bytes() == FIXTURE.read_bytes()


def test_positions_are_taken_from_millimetres_to_metres(scenario: Path) -> None:
    from arena_simulation_setup.shared.track import Track

    walker = Track.load(scenario / "ped_2.csv").state(2.0)
    assert (walker.x, walker.y) == pytest.approx((2.0, 1.0), abs=1e-3)


def test_long_gaps_stay_open(scenario: Path) -> None:
    from arena_simulation_setup.shared.track import Track

    track = Track.load(scenario / "ped_10.csv")
    assert track.spans == [pytest.approx((0.0, 1.0)), pytest.approx((3.0, 4.0))]
    assert track.state(2.0) is None


def test_robot_is_its_own_track_and_the_carried_object_is_left_out(scenario: Path) -> None:
    from arena_simulation_setup.shared.track import Track
    from arena_simulation_setup.tree.World import WorldIdentifier

    from arena_runtime.datasets.thor_magni import ROBOT_TRACK

    world = scenario.parents[1]
    loaded = WorldIdentifier(world.name).load(world).scenario(ITEM).resolve_sync().load()
    assert sorted(human.name for human in loaded.humans) == ["ped_10", "ped_2"]
    (robot,) = loaded.robots
    (phase,) = robot.phases
    end = Track.load(scenario / ROBOT_TRACK)
    assert not phase.hold
    assert (phase.pose.position.x, phase.pose.position.y) == pytest.approx((end.x[-1], end.y[-1]), abs=1e-3)
    assert (phase.ref.mobile.track, phase.ref.mobile.timing) == (ROBOT_TRACK, "time")
    state = Track.load(scenario / ROBOT_TRACK).state(2.0)
    assert (state.x, state.y) == pytest.approx((2.0, 1.0), abs=1e-3)


def test_robot_heading_comes_from_its_rotation_not_its_motion(scenario: Path) -> None:
    from arena_simulation_setup.shared.track import Track

    from arena_runtime.datasets.thor_magni import ROBOT_TRACK

    assert Track.load(scenario / ROBOT_TRACK).state(2.0).yaw == pytest.approx(math.pi / 2, abs=1e-3)


def test_attribution(scenario: Path) -> None:
    from arena_assets.importers import ATTRIBUTION_FILE, read_attribution

    from arena_runtime.datasets.thor_magni import RECORD

    attribution = read_attribution(scenario.parents[1] / ATTRIBUTION_FILE)
    assert (attribution.license, attribution.url) == ("CC-BY-4.0", f"https://zenodo.org/records/{RECORD}")
    assert "Schreiter" in attribution.authors
