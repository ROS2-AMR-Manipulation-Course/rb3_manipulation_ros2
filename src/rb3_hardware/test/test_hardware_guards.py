"""Guard tests for rb3_hardware.hardware.launch.py. No robot, no network, no real driver."""
import os
import signal
import subprocess
import time

import pytest

LAUNCH = ['ros2', 'launch', 'rb3_hardware', 'hardware.launch.py']


def run(args, wait=8):
    p = subprocess.Popen(LAUNCH + args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, start_new_session=True)
    try:
        out, _ = p.communicate(timeout=wait)
        return p.returncode, out
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGINT)
        try:
            out, _ = p.communicate(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            out, _ = p.communicate()
        return None, out


@pytest.mark.parametrize('args,msg', [
    ([], 'robot_ip'),                                                    # missing robot_ip
    (['robot_ip:=not_an_ip'], 'not a valid IPv4'),
    (['robot_ip:=192.168.0.10'], 'confirm_hardware'),  # real driver without confirm
    (['robot_ip:=192.168.0.10', 'cb_simulation:=false'], 'confirm_hardware'),
    (['robot_ip:=192.168.0.10', 'confirm_hardware:=true', 'speed_scaling:=0.5'],
     'allow_high_speed'),
    (['robot_ip:=192.168.0.10', 'confirm_hardware:=maybe'], 'must be true or false'),
])
def test_refuses_to_start(args, msg):
    rc, out = run(args)
    assert rc not in (None, 0), out
    assert msg in out, out
    started = 'ros2_control_node' in out and 'started with pid' in out
    assert not started, out


def test_fake_hardware_graph_works():
    """use_fake_hardware:=true needs no confirm and activates both controllers."""
    p = subprocess.Popen(LAUNCH + ['robot_ip:=192.168.0.10', 'use_fake_hardware:=true'],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                         start_new_session=True)
    try:
        deadline = time.time() + 60
        active = set()
        while time.time() < deadline and len(active) < 2:
            r = subprocess.run(['ros2', 'control', 'list_controllers'],
                               capture_output=True, text=True, timeout=20)
            active = {ln.split()[0] for ln in r.stdout.splitlines() if 'active' in ln}
            time.sleep(2)
        assert {'joint_state_broadcaster', 'joint_trajectory_controller'} <= active, r.stdout
    finally:
        os.killpg(p.pid, signal.SIGINT)
        try:
            out, _ = p.communicate(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            out, _ = p.communicate()
    assert 'RB3HardwareInterface' not in out, 'real plugin must not load in fake mode'
