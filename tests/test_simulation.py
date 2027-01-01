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


def simulate(cwd, *options, walkingareas="false", begin=0):
    """Two hubs in opposite corners of a grid, 12 car trips from corner to corner, no additional file."""
    run(cwd, os.path.join(SUMO_HOME, "bin", "netgenerate"), "--grid", "--grid.number", 6, "--grid.length", 300,
        "--default.sidewalk-width", 2, "--walkingareas", walkingareas, "-o", "grid.net.xml")
    trips = "".join(f'<trip id="t{i}" type="car" depart="{begin + i}" from="A0B0" to="E5F5"/>' for i in range(12))
    (cwd / "veh.rou.xml").write_text(f'<routes><vType id="car" vClass="passenger"/>{trips}</routes>')
    (cwd / "sim.sumocfg").write_text('<configuration><input><net-file value="grid.net.xml"/>'
                                     '<route-files value="veh.rou.xml"/></input>'
                                     f'<time><begin value="{begin}"/></time></configuration>')
    shutil.copy(ROOT / "defaultView.xml", cwd)
    run(cwd, sys.executable, ROOT / "createUamHubs.py", "sim.sumocfg", 150, 150, 1350, 1350)
    run(cwd, sys.executable, ROOT / "uamTraCI.py", "--nogui", "-v", "sparse", "--uam_start_density", 1.0,
        "--scenario_path", "2_uam_hubs_sim.sumocfg", *options)
    return read_log(cwd, "uam-log"), read_log(cwd, "uam-taxi-log")


def read_log(cwd, name):
    log, = cwd.glob(f"results/*/*/{name}-*.csv")
    with open(log, newline="") as file:
        return list(csv.DictReader(file, delimiter=";"))


@pytest.mark.parametrize("walkingareas", ["false", "true"])
def test_customers_fly_between_two_hubs(tmp_path, walkingareas):
    customers, _ = simulate(tmp_path, "--time_steps", 700, walkingareas=walkingareas)

    states = {row["state"] for row in customers}
    assert "flying" in states
    assert "onlyWalking" not in states


def test_step_length_below_one_second(tmp_path):
    _, taxis = simulate(tmp_path, "--time_steps", 5, "--step_length", 0.1)

    steps = sorted({float(row["step"]) for row in taxis})
    assert steps[:4] == [0, 0.1, 0.2, 0.3]
    assert steps[-1] == 5


def test_duration_counts_from_the_begin_of_the_scenario(tmp_path):
    _, taxis = simulate(tmp_path, "--time_steps", 20, begin=3600)

    assert int(taxis[-1]["step"]) == 20


def test_missing_scenario_is_explained(tmp_path):
    with pytest.raises(AssertionError, match='The scenario "missing.sumocfg" does not exist'):
        run(tmp_path, sys.executable, ROOT / "uamTraCI.py", "--nogui", "--scenario_path", "missing.sumocfg")
