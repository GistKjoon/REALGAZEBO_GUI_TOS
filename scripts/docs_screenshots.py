#!/usr/bin/env python3
"""Render the full manual screenshot set into docs/images/."""
import math
import os
import random
import sys
import time

os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from realgazebo_gui import app as gui

import tempfile

# Deterministic shots: never read or touch the user's saved settings.
gui.CONFIG_PATH = os.path.join(tempfile.gettempdir(), "realgazebo_docs_config.json")

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "docs", "images")
os.makedirs(OUT, exist_ok=True)

qapp = gui.QApplication(sys.argv)
gui.apply_dark_theme(qapp, gui.FONT_SCALE_OPTIONS[gui.DEFAULT_FONT_SCALE_LABEL])
win = gui.MainWindow()
win.resize_for_font_scale()
win.show()
qapp.processEvents()


def shot(name, widget=None):
    qapp.processEvents()
    (widget or win).grab().save(f"{OUT}/{name}.png")
    print("saved", name)


registry = {
    1: {"vehicle_id": 1, "model_index": 0, "vehicle_type": "x500", "spawn_x": 0.0, "spawn_y": 0.0, "spawn_z": 1.0, "yaw": 0.0},
    2: {"vehicle_id": 2, "model_index": 1, "vehicle_type": "x500", "spawn_x": 0.0, "spawn_y": -12.0, "spawn_z": 1.0, "yaw": 0.0},
    3: {"vehicle_id": 3, "model_index": 2, "vehicle_type": "boat", "spawn_x": 14.0, "spawn_y": -6.0, "spawn_z": 0.0, "yaw": 0.0},
}
tabs = win.tabs
ops = win.ops_tab
alloc = win.allocation_tab

# --- 1. Simulation tab: single then mixed layout ---
tabs.setCurrentIndex(0)
shot("tab-simulation-single")
win.simulation_tab.mode_combo.setCurrentText("mixed")
shot("tab-simulation-mixed")
win.simulation_tab.mode_combo.setCurrentText("single")
qapp.processEvents()

# --- Seed shared demo state ---
ops.set_registry(registry)
alloc.set_preview_registry(registry)
win.episode_tab.set_preview_registry(registry)
ops.load_zones([
    {"zone_id": 1, "kind": "keep_out", "shape": "polygon", "name": "관제탑",
     "points": [[-2, 12], [6, 16], [10, 8], [2, 5]], "min_alt": 0, "max_alt": 30, "enabled": True},
    {"zone_id": 2, "kind": "keep_out", "shape": "circle", "center": [26, 12], "radius": 6,
     "name": "레이더", "enabled": True},
    {"zone_id": 3, "kind": "keep_in", "shape": "polygon", "name": "작전구역",
     "points": [[-30, -30], [35, -30], [35, 25], [-30, 25]], "enabled": True},
])

rng = random.Random(7)
tasks = [
    {"task_id": i + 1, "x": rng.uniform(-25, 30), "y": rng.uniform(-25, 20), "z": 8.0,
     "hold_s": 4.0, "priority": rng.choice([1.0, 2.0, 3.0]),
     "earliest_s": 0.0, "latest_s": rng.choice([0.0, 0.0, 90.0]),
     "required_vehicle_type": rng.choice(["", "", "공중"]), "status": "pending"}
    for i in range(9)
]
alloc.load_tasks(tasks)
alloc.algorithm.setCurrentText("murdtap")
options = alloc.options.toPlainText()
alloc.options.setPlainText(options.replace('"adaptive_rho": false', '"adaptive_rho": true'))
alloc.allocate()

# --- 2. Allocation tab with murdtap result, sparkline, gap readout ---
tabs.setCurrentIndex(4)
shot("tab-allocation-murdtap")

# --- Feed a live flight so trails/statuses exist; record it for replay ---
ops._toggle_recording()
for step in range(50):
    t = step / 7.0
    ops.set_statuses({
        1: {"vehicle_id": 1, "state": "active", "battery_remaining": 0.85 - 0.002 * step,
            "world_x": 9.0 * math.cos(t), "world_y": 7.0 * math.sin(t), "world_z": 3.0, "link_state": "ok"},
        2: {"vehicle_id": 2, "state": "low_battery" if step > 40 else "active",
            "battery_remaining": max(0.08, 0.5 - 0.006 * step),
            "world_x": -5.0 + 0.3 * step, "world_y": -13.0 + 0.2 * step, "world_z": 4.0, "link_state": "ok"},
        3: {"vehicle_id": 3, "state": "active", "battery_remaining": 0.7,
            "world_x": 14.0 + 0.12 * step, "world_y": -6.0 - 0.06 * step, "world_z": 0.0, "link_state": "ok"},
    })
run_path = ops.recorder.path
ops._toggle_recording()

# --- 3. Ops tab: full COP ---
tabs.setCurrentIndex(1)
shot("tab-ops-cop")

# Zone editing in progress (draft polygon)
ops.zone_edit.setChecked(True)
ops.map.zone_draft = [(18.0, -16.0), (30.0, -19.0), (33.0, -8.0), (23.0, -5.0)]
ops.map.update()
shot("feature-zone-editing")
ops.zone_edit.setChecked(False)

# --- 4. Replay tab with the recorded run scrubbed to 70% ---
win.replay_tab.load_run(run_path)
win.replay_tab.slider.setValue(int(len(win.replay_tab.status_frames) * 0.7))
tabs.setCurrentIndex(2)
shot("tab-replay")

# --- 5. Episode tab with an area-search team play ---
win.episode_tab.play_kind.setCurrentText("영역 수색")
win.episode_tab.generate_play()
tabs.setCurrentIndex(3)
shot("tab-episode-teamplay")

# --- 6. Copilot tab ---
tabs.setCurrentIndex(5)
shot("tab-copilot")

# --- 7. System tab ---
tabs.setCurrentIndex(6)
shot("tab-system")

# --- Dialogs ---
alloc.vehicle_states[2] = "failed"
coa_options = alloc._build_coa_options()
coa = gui.CoaDialog(coa_options, win)
coa.show()
shot("dialog-coa", coa)
coa.close()

rules = gui.RulesDialog(ops.rules, win)
rules.show()
shot("dialog-rules", rules)
rules.close()

spawn = gui.SpawnEditDialog({"vehicle_type": "x500", "spawn_x": 3.0, "spawn_y": -4.0, "spawn_z": 1.0, "yaw": 0.0}, win)
spawn.show()
shot("dialog-spawn-edit", spawn)
spawn.close()

help_dialog = gui.QDialog(win)
help_dialog.setWindowTitle("운영 도움말")
help_dialog.resize(760, 640)
help_layout = gui.QVBoxLayout(help_dialog)
help_text = gui.QTextEdit(help_dialog)
help_text.setReadOnly(True)
help_text.setPlainText(gui.HELP_TEXTS["ops"])
help_layout.addWidget(help_text)
help_dialog.show()
shot("dialog-help", help_dialog)
help_dialog.close()

zone_manager = gui.ZoneManagerDialog(ops.zones, win)
zone_manager.show()
zone_manager.table.selectRow(0)
shot("dialog-zone-manager", zone_manager)
zone_manager.close()

# --- Real satellite basemap over GIST (needs network or a warm tile cache) ---
try:
    ops.load_basemap_settings(
        {"source": "esri", "lat": 35.2281, "lon": 126.8430, "radius_m": 600.0, "opacity": 0.9}
    )
    deadline = time.time() + 60
    while ops.map.base_map is None and time.time() < deadline:
        qapp.processEvents()
        time.sleep(0.05)
    if ops.map.base_map is not None:
        # Campus-scale positions so vehicles are visible over the 600 m map.
        for step in range(40):
            t = step / 6.0
            ops.set_statuses({
                1: {"vehicle_id": 1, "state": "active", "battery_remaining": 0.82,
                    "world_x": 180.0 * math.cos(t), "world_y": 140.0 * math.sin(t),
                    "world_z": 30.0, "link_state": "ok"},
                2: {"vehicle_id": 2, "state": "active", "battery_remaining": 0.55,
                    "world_x": -40.0 + 6.0 * step, "world_y": -30.0 - 3.0 * step,
                    "world_z": 30.0, "link_state": "ok"},
                3: {"vehicle_id": 3, "state": "active", "battery_remaining": 0.7,
                    "world_x": 60.0 - 5.0 * step, "world_y": 20.0 + 4.0 * step,
                    "world_z": 0.0, "link_state": "ok"},
            })
        tabs.setCurrentIndex(1)
        shot("feature-basemap")
        ops.basemap_settings = None
        ops.basemapChanged.emit(None)
except Exception as exc:
    print("basemap shot skipped:", exc)

# --- Light theme ---
win.shared.theme_combo.setCurrentText("라이트")
tabs.setCurrentIndex(1)
shot("theme-light-ops")
tabs.setCurrentIndex(4)
shot("theme-light-allocation")
win.shared.theme_combo.setCurrentText("다크")
qapp.processEvents()

print("DONE:", len(os.listdir(OUT)), "images in", OUT)
