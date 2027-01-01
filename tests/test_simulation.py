import csv
import os
import pathlib
import shutil
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SUMO_HOME = os.environ.get("SUMO_HOME") or pytest.importorskip("sumo").SUMO_HOME


def run(cwd, *command):
    result = subprocess.run([str(c) for c in command], cwd=cwd, env={**os.environ, "SUMO_HOME": SUMO_HOME},
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.parametrize("walkingareas", ["false", "true"])
def test_customers_fly_between_two_hubs(tmp_path, walkingareas):
    """Two hubs in opposite corners of a grid, 12 car trips from corner to corner, no additional file."""
    run(tmp_path, os.path.join(SUMO_HOME, "bin", "netgenerate"), "--grid", "--grid.number", 6, "--grid.length", 300,
        "--default.sidewalk-width", 2, "--walkingareas", walkingareas, "-o", "grid.net.xml")
    trips = "".join(f'<trip id="t{i}" type="car" depart="{i}" from="A0B0" to="E5F5"/>' for i in range(12))
    (tmp_path / "veh.rou.xml").write_text(f'<routes><vType id="car" vClass="passenger"/>{trips}</routes>')
    (tmp_path / "sim.sumocfg").write_text('<configuration><input><net-file value="grid.net.xml"/>'
                                          '<route-files value="veh.rou.xml"/></input></configuration>')
    shutil.copy(ROOT / "defaultView.xml", tmp_path)

    run(tmp_path, sys.executable, ROOT / "createUamHubs.py", "sim.sumocfg", 150, 150, 1350, 1350)
    run(tmp_path, sys.executable, ROOT / "uamTraCI.py", "--nogui", "--time_steps", 700, "-v", "sparse",
        "--uam_start_density", 1.0, "--scenario_path", "2_uam_hubs_sim.sumocfg")

    log, = tmp_path.glob("results/*/*/uam-log-*.csv")
    with open(log, newline="") as file:
        states = {row["state"] for row in csv.DictReader(file, delimiter=";")}
    assert "flying" in states
    assert "onlyWalking" not in states
