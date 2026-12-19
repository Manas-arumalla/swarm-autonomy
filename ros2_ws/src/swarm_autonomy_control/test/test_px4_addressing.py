"""Lock the per-vehicle PX4 addressing that the multi-drone launch depends on.

Commander drops a vehicle_command whose target_system is not its own MAV_SYS_ID (instance + 1)
or 0, so a wrong id fails silently: only drone 0 would ever arm.
"""
import re
from pathlib import Path

import pytest

from swarm_autonomy_control.px4_frames import px4_dds_namespace, px4_system_id

_SRC = Path(__file__).resolve().parents[2]
_REPO = _SRC.parents[1]


def test_system_id_is_instance_plus_one():
    assert [px4_system_id(i) for i in range(4)] == [1, 2, 3, 4]


def test_system_ids_are_unique_and_never_broadcast():
    ids = [px4_system_id(i) for i in range(20)]
    assert len(set(ids)) == len(ids)
    assert 0 not in ids                     # 0 would broadcast to every vehicle


def test_negative_drone_id_rejected():
    with pytest.raises(ValueError):
        px4_system_id(-1)
    with pytest.raises(ValueError):
        px4_dds_namespace(-1)


def test_namespace_matches_multi_drone_launch():
    launch = (_SRC / "swarm_autonomy_bringup" / "launch" / "multi_drone.launch.py").read_text()
    assert 'ns = f"drone_{i}"' in launch
    assert px4_dds_namespace(2) == "drone_2"


def test_launch_sim_sets_matching_px4_namespace():
    script = (_REPO / "sim" / "launch_sim.sh").read_text()
    assert re.search(r'PX4_UXRCE_DDS_NS="drone_\$i"', script)
