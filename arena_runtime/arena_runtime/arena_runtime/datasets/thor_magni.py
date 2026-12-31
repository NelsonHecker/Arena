"""THOR-MAGNI Scenario 3 recordings, people and one teleoperated robot, as replay scenarios on an open floor around the tracked area."""

from __future__ import annotations

import csv
import itertools
import re
import zipfile
from collections.abc import Iterator
from pathlib import Path

import attrs
import numpy as np
from arena_simulation_setup.generative.world.world_generator import save_generated
from arena_simulation_setup.shared.track import Track
from arena_simulation_setup.tree.World import WorldView
from arena_simulation_setup.tree.World.Scenario import ScenarioView

from arena_assets.importers import ATTRIBUTION_FILE, IMPORTERS, Attribution, Importer, import_root, write_attribution
from arena_assets.importers.providers import Http, Provider
from arena_runtime.datasets.eth_ucy import Body, open_floor, scenario_files, tracks

RECORD = 13865754
BASE_URL = f"https://zenodo.org/records/{RECORD}/files"
ARCHIVE = "THOR_MAGNI.zip"
RECORDINGS = "THOR_MAGNI/CSVs_Scenarios/Scenario_3"
ROBOT = "DARKO_Robot"
ROBOT_TRACK = "robot.csv"
MM_PER_M = 1000.0
MARGIN_M = 2.0
END_TOLERANCE_M = 0.05
LICENSE = "CC-BY-4.0"
AUTHORS = "Tim Schreiter, Tiago Rodrigues de Almeida, Yufei Zhu, Eduardo Gutierrez Maestro, Lucas Morillo-Mendez, Andrey Rudenko, Luigi Palmieri, Tomasz P. Kucner, Martin Magnusson, Achim J. Lilienthal"
CITATION = "Schreiter et al., THOR-MAGNI: A large-scale indoor motion capture recording of human movement and robot interaction, IJRR 2024, doi:10.5281/zenodo.13865754"
ITEMS = {f"{day}_{drive}_r{run}": f"THOR-Magni_{day}_{drive.upper()}_R{run}.csv" for day, drive, run in itertools.product(("120522", "130522", "170522", "180522"), ("sc3a", "sc3b"), (1, 2))}

_PERSON = re.compile(r"Helmet_(\d+)")
_CENTROID = " Centroid_X"


def recording(item: str) -> str:
    try:
        return ITEMS[item]
    except KeyError:
        raise KeyError(f"no THOR-MAGNI recording '{item}', items: {', '.join(ITEMS)}") from None


def _value(cell: str) -> float:
    return float(cell) if cell not in ("", "N/A") else np.nan


def read_recording(path: Path) -> tuple[Body, Body, list[Body]]:
    """The robot, the unit vector it faces and every helmet wearer of a merged CSV in meters, missing samples left out."""
    with open(path, newline="", encoding="utf-8") as f:
        rows = csv.reader(f)
        header = next(row for row in rows if row and row[0] == "Frame")
        bodies = [column.removesuffix(_CENTROID) for column in header if column.endswith(_CENTROID)]
        names = {ROBOT: "robot"} | {body: f"ped_{found[1]}" for body in bodies if (found := _PERSON.fullmatch(body))}
        columns = [header.index("Time"), *(header.index(f"{body} Centroid_{axis}") for body in names for axis in "XY")]
        columns += [header.index(f"{ROBOT} R{n}") for n in (0, 1)]
        values = np.array([[_value(row[i]) for i in columns] for row in rows if row])
    t = values[:, 0]
    read: list[Body] = []
    for n, name in enumerate(names.values()):
        x, y = values[:, 1 + 2 * n] / MM_PER_M, values[:, 2 + 2 * n] / MM_PER_M
        seen = np.isfinite(x) & np.isfinite(y)
        read.append(Body(name, t[seen], x[seen], y[seen]))
    oriented = np.isfinite(values[:, -2:]).all(axis=1)
    facing = Body("facing", t[oriented], values[oriented, -2], values[oriented, -1])
    robot, *people = read
    return robot, facing, [body for body in people if len(body.t) > 1]


def faced(track: Track, facing: Body) -> Track:
    """The track heading where the body was oriented, which a sideways drive does not share with its motion."""
    return attrs.evolve(track, yaw=np.arctan2(np.interp(track.t, facing.t, facing.y), np.interp(track.t, facing.t, facing.x)))


def robot_entry(track: Track) -> dict:
    """Scenario robot going to the end of its recorded track, which a scripted mobile driver follows in time."""
    start, end = ([round(float(axis[i]), 3) for axis in (track.x, track.y, track.yaw)] for i in (0, -1))
    return {"start": start, "phases": [{"goto": end, "tolerance_radius": END_TOLERANCE_M, "ref": {"mobile": {"track": ROBOT_TRACK, "timing": "time"}}}]}


class ThorMagni(Importer):
    meta = IMPORTERS.meta("scenario", "thor_magni")

    @classmethod
    def default_provider(cls) -> Provider:
        return Http(BASE_URL)

    @classmethod
    def default_out(cls) -> Path:
        return import_root() / "worlds"

    def items(self) -> Iterator[str]:
        return iter(ITEMS)

    def fetch(self, item: str) -> Path:
        name = recording(item)
        target = self.cache / RECORDINGS / name
        if not target.is_file():
            with zipfile.ZipFile(self.provider.get(ARCHIVE, self.cache / ARCHIVE)) as z:
                member = next(member for member in z.namelist() if member.endswith(f"/Scenario_3/{name}"))
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(z.read(member))
        return target

    def convert(self, item: str, src: Path, out: Path) -> str:
        robot, facing, people = read_recording(src)
        driven = faced(tracks([robot])[robot.name], facing)
        played = tracks(people)
        floor = open_floor(np.vstack([np.column_stack([body.x, body.y]) for body in (robot, *people)]), MARGIN_M)
        files = scenario_files(item, played, [robot_entry(driven)])
        files[f"scenarios/{item}/{ROBOT_TRACK}"] = driven.dumps()
        world = f"thor_magni_{item}"
        save_generated(WorldView(out / world), floor, files)
        ScenarioView(out / world / "scenarios" / item).load()
        return f"{world}/scenarios/{item}"

    def import_item(self, item: str, out: Path) -> Path:
        target = super().import_item(item, out)
        write_attribution(target.parents[1] / ATTRIBUTION_FILE, self.attribution(item))
        return target

    def attribution(self, item: str) -> Attribution:
        return Attribution(source="THOR-MAGNI Scenario 3", url=f"https://zenodo.org/records/{RECORD}", license=LICENSE, authors=AUTHORS, citation=CITATION)
