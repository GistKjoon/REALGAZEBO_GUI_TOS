#!/usr/bin/env python3
"""Headless GUI smoke test: tabs, plays, allocation, rules, recorder/replay.

Requires PyQt but no display (uses the offscreen platform) and no ROS/Gazebo.
"""
import json
import os
import sys
import tempfile
from types import SimpleNamespace
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from realgazebo_gui import app as gui

# Isolate from (and never touch) the user's real saved settings.
gui.CONFIG_PATH = os.path.join(tempfile.gettempdir(), "realgazebo_gui_test_config.json")
if os.path.exists(gui.CONFIG_PATH):
    os.remove(gui.CONFIG_PATH)

REGISTRY = {
    1: {"vehicle_id": 1, "model_index": 0, "vehicle_type": "x500",
        "spawn_x": 0.0, "spawn_y": 0.0, "spawn_z": 1.0, "yaw": 0.0},
    2: {"vehicle_id": 2, "model_index": 1, "vehicle_type": "x500",
        "spawn_x": 0.0, "spawn_y": -12.0, "spawn_z": 1.0, "yaw": 0.0},
}


def build_window(qapp):
    gui.apply_dark_theme(qapp, 2.0)
    win = gui.MainWindow()
    win.show()
    qapp.processEvents()
    return win


def load_episode_runner():
    """Import episode_runner without ROS (only its pure coordinate code is used)."""
    ros = ("rclpy", "rclpy.node", "rclpy.qos", "px4_msgs", "px4_msgs.msg")
    stubs = {name: mock.MagicMock() for name in ros}
    stubs["rclpy.node"].Node = object
    with mock.patch.dict(sys.modules, stubs):
        import episode_runner
    return episode_runner


def check_world_axes(win):
    """World X=east, Y=north (Gazebo ENU) <-> PX4 local x=north, y=east (NED)."""
    runner = load_episode_runner().EpisodeRunner
    frame = SimpleNamespace(position_frame="world_xy_local_z")
    spawn = REGISTRY[2]
    north, east, down = runner._resolve_position_step_xy_ned(
        frame, spawn["spawn_x"], spawn["spawn_y"], {"x": 10.0, "y": -9.0, "z": 5.0}
    )
    assert (north, east, down) == (3.0, 10.0, -5.0), (north, east, down)

    # The GUI maps the same PX4 position back to where the waypoint was placed.
    panel = win.simulation_tab.agent_status
    with mock.patch.object(panel, "registry", REGISTRY), mock.patch.object(panel, "statuses", {}):
        panel._handle_line(json.dumps({
            "type": "snapshot",
            "vehicles": {"2": {"local_x": north, "local_y": east, "local_z": down, "link_state": "ok"}},
        }))
        status = panel.get_statuses()[2]
    assert (status["world_x"], status["world_y"]) == (10.0, -9.0), status
    assert status["world_z"] == spawn["spawn_z"] + 5.0, status


def test_all(qapp, win):
    check_world_axes(win)

    tabs = win.tabs
    labels = [tabs.tabText(i) for i in range(tabs.count())]
    assert labels == ["시뮬레이션", "운영", "재생", "에피소드", "작업 할당", "코파일럿", "시스템"], labels

    # Team play generation through the UI.
    win.episode_tab.set_preview_registry(REGISTRY)
    win.episode_tab.play_kind.setCurrentText("영역 수색")
    win.episode_tab.generate_play()
    assert win.episode_tab.episodes.get(1) and win.episode_tab.episodes.get(2)

    # Allocation with a windowed, domain-restricted task via cbba.
    alloc = win.allocation_tab
    alloc.set_preview_registry(REGISTRY)
    alloc.load_tasks([
        {"task_id": 1, "x": 10, "y": 5, "z": 8, "hold_s": 4, "priority": 2,
         "earliest_s": 0, "latest_s": 60, "required_vehicle_type": "공중", "status": "pending"},
        {"task_id": 2, "x": -8, "y": -6, "z": 8, "hold_s": 4, "priority": 1,
         "earliest_s": 0, "latest_s": 0, "required_vehicle_type": "", "status": "pending"},
    ])
    alloc.algorithm.setCurrentText("cbba")
    assert alloc.allocate()
    assert "기준선" in alloc.result.toPlainText()

    # Rule escalation: low battery -> mark failed -> reflected in both tabs.
    ops = win.ops_tab
    ops.set_registry(REGISTRY)
    ops.rules["low_battery"]["threshold"] = 30.0
    ops.rules["low_battery"]["effect"] = "mark_failed"
    ops.set_statuses({
        2: {"vehicle_id": 2, "state": "low_battery", "battery_remaining": 0.2,
            "world_x": 1.0, "world_y": -10.0, "world_z": 3.0, "link_state": "ok"},
    })
    qapp.processEvents()
    assert alloc.vehicle_states.get(2) == "failed"
    assert ops.manual_states.get(2) == "failed"

    # Recorder -> replay round trip.
    with tempfile.TemporaryDirectory() as tmp:
        ops.recorder.directory = tmp
        ops._toggle_recording()
        for step in range(5):
            ops.set_statuses({
                1: {"vehicle_id": 1, "state": "active", "battery_remaining": 0.9,
                    "world_x": float(step), "world_y": 0.0, "world_z": 3.0, "link_state": "ok"},
            })
        run_path = ops.recorder.path
        ops._toggle_recording()
        win.replay_tab.load_run(run_path)
        assert len(win.replay_tab.status_frames) == 5
        win.replay_tab.slider.setValue(4)
        qapp.processEvents()

    # COA options come back for a degraded fleet.
    coa = alloc._build_coa_options()
    assert coa and coa[0]["title"] == "전역 재할당"


if __name__ == "__main__":
    qapp = gui.QApplication(sys.argv)
    win = build_window(qapp)
    try:
        test_all(qapp, win)
    except AssertionError as exc:
        print(f"FAIL test_gui_smoke: {exc}")
        raise SystemExit(1)
    print("PASS test_gui_smoke")
    raise SystemExit(0)
