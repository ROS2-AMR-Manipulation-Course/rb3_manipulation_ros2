"""Unit tests of the world selection in launch/sim.launch.py. No ROS graph, no Gazebo."""
import importlib.util
import os

import pytest
from launch import LaunchContext
from launch.actions import SetLaunchConfiguration

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_spec = importlib.util.spec_from_file_location("sim_launch", os.path.join(PKG, "launch", "sim.launch.py"))
sim = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sim)


def resolve(**args):
    return sim.resolve_world(args, PKG)


@pytest.mark.parametrize("world,name,tool,spawn_z,objects,spawner,camera", [
    ("empty", "rb3_empty", "auto", "0.0", "none", False, False),
    ("pick_place", "rb3_pick_place", "auto", "0.0", "cube_red,cube_blue,cube_yellow", False, False),
    ("conveyor", "rb3_conveyor", "vacuum", "0.0", "none", True, False),
    ("drawing", "rb3_drawing", "marker", "0.0", "none", False, False),
    ("warehouse", "warehouse_sorting", "vacuum", "0.2", "none", False, True),
])
def test_preset_defaults(world, name, tool, spawn_z, objects, spawner, camera):
    r = resolve(world=world)
    assert os.path.isfile(r["world_path"])
    assert (r["world_name"], r["tool"], r["spawn_z"], r["suction_objects"], r["spawn_packages"],
            r["camera_pose"] is not None) == (name, tool, spawn_z, objects, spawner, camera)


def test_default_world_is_empty():
    assert resolve()["world_name"] == "rb3_empty"


def test_file_name_and_full_path_get_the_same_defaults_as_the_preset():
    preset = resolve(world="pick_place")
    assert resolve(world="rb3_pick_place.sdf") == preset
    assert resolve(world=os.path.join(PKG, "worlds", "rb3_pick_place.sdf")) == preset


def test_custom_file_reads_its_world_name_and_gets_no_extras(tmp_path):
    f = tmp_path / "mine.sdf"
    f.write_text('<sdf version="1.9"><world name="my_world"/></sdf>')
    r = resolve(world=str(f))
    assert (r["world_name"], r["tool"], r["suction_objects"], r["camera_pose"]) == ("my_world", "auto", "none", None)


def test_arguments_override_the_preset():
    r = resolve(world="warehouse", tool="none", spawn_z="0.5", camera="false")
    assert (r["tool"], r["spawn_z"], r["camera_pose"]) == ("none", "0.5", None)
    assert resolve(world="conveyor", spawn_packages="false")["spawn_packages"] is False


def test_suction_switch():
    on = resolve(world="warehouse", suction="true")
    assert on["suction_objects"] == "pkg_s1,pkg_m1,pkg_l1,pkg_s2"
    assert on["suction_config"].endswith("warehouse_scene.yaml")
    assert resolve(world="pick_place", suction="false")["suction_objects"] == "none"
    assert resolve(world="warehouse", suction_objects="pkg_l1")["suction_objects"] == "pkg_l1"
    assert resolve(world="warehouse", suction="false", suction_objects="pkg_l1")["suction_objects"] == "none"


@pytest.mark.parametrize("args,message", [
    ({"world": "moon"}, "unknown world"),
    ({"world": "empty", "suction": "true"}, "no suction objects"),
    ({"world": "empty", "spawn_packages": "true"}, "needs the conveyor world"),
    ({"world": "empty", "camera": "true"}, "no camera preset"),
])
def test_bad_combinations_are_refused(args, message):
    with pytest.raises(RuntimeError, match=message):
        resolve(**args)


@pytest.mark.parametrize("world,spawn_z,world_name", [("pick_place", "0.0", "rb3_pick_place"),
                                                     ("warehouse", "0.2", "warehouse_sorting")])
def test_later_launch_files_see_real_values_not_empty_placeholders(world, spawn_z, world_name):
    """Regression: camera_sim.launch.py included after sim.launch.py got spawn_z "" and float() failed."""
    context = LaunchContext()
    context.launch_configurations.update(
        {k: "" for k in sim.PRESET_ARGS}, world=world, headless="true", model_id="rb3_1200e", with_gripper="false",
        interval="6.0")
    for action in sim.launch_setup(context):
        if isinstance(action, SetLaunchConfiguration):
            action.execute(context)
    assert context.launch_configurations["spawn_z"] == spawn_z
    assert context.launch_configurations["world_name"] == world_name
    assert context.launch_configurations["tool"] != ""


def test_only_the_warehouse_has_the_controllable_belt():
    # the conveyor world's belt runs by itself and must not get a second publisher on its speed topic
    assert resolve(world="warehouse")["belt"] is True
    assert resolve(world="warehouse_sorting.sdf")["belt"] is True
    for world in ("empty", "pick_place", "conveyor", "drawing"):
        assert resolve(world=world)["belt"] is False
