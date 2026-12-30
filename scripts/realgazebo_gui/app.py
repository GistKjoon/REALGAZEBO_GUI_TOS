#!/usr/bin/env python3
"""PyQt launcher for RealGazebo-ROS2."""

import json
import math
import os
import queue
import sys
import threading
import time
from typing import Dict, List, Optional

try:
    from PyQt6.QtCore import QPointF, QProcess, QRectF, Qt, QTimer, pyqtSignal as Signal
    from PyQt6.QtGui import (
        QColor,
        QFont,
        QImage,
        QKeySequence,
        QPainter,
        QPalette,
        QPen,
        QPolygonF,
        QShortcut,
        QTextCursor,
    )
    from PyQt6.QtWidgets import (
        QAbstractItemView,
        QApplication,
        QCheckBox,
        QComboBox,
        QDialog,
        QDialogButtonBox,
        QDoubleSpinBox,
        QFileDialog,
        QFormLayout,
        QFrame,
        QGridLayout,
        QGroupBox,
        QHBoxLayout,
        QHeaderView,
        QLabel,
        QLineEdit,
        QListWidget,
        QListWidgetItem,
        QMainWindow,
        QMessageBox,
        QPlainTextEdit,
        QPushButton,
        QRadioButton,
        QScrollArea,
        QSlider,
        QSpinBox,
        QSplitter,
        QTabWidget,
        QTableWidget,
        QTableWidgetItem,
        QTextEdit,
        QVBoxLayout,
        QWidget,
    )

    QT_API = "PyQt6"
except ImportError:
    try:
        from PyQt5.QtCore import QPointF, QProcess, QRectF, Qt, QTimer, pyqtSignal as Signal
        from PyQt5.QtGui import (
            QColor,
            QFont,
            QImage,
            QKeySequence,
            QPainter,
            QPalette,
            QPen,
            QPolygonF,
            QTextCursor,
        )
        from PyQt5.QtWidgets import QShortcut
        from PyQt5.QtWidgets import (
            QAbstractItemView,
            QApplication,
            QCheckBox,
            QComboBox,
            QDialog,
            QDialogButtonBox,
            QDoubleSpinBox,
            QFileDialog,
            QFormLayout,
            QFrame,
            QGridLayout,
            QGroupBox,
            QHBoxLayout,
            QHeaderView,
            QLabel,
            QLineEdit,
            QListWidget,
            QListWidgetItem,
            QMainWindow,
            QMessageBox,
            QPlainTextEdit,
            QPushButton,
            QRadioButton,
            QScrollArea,
            QSlider,
            QSpinBox,
            QSplitter,
            QTabWidget,
            QTableWidget,
            QTableWidgetItem,
            QTextEdit,
            QVBoxLayout,
            QWidget,
        )

        QT_API = "PyQt5"
    except ImportError as exc:
        raise SystemExit(
            "PyQt is required to run this launcher. Install python3-pyqt6 or python3-pyqt5."
        ) from exc

from . import backend
from .support.mission_checks import (
    allocation_conflict_warnings,
    allocation_metrics,
    validate_task_set,
)
from .i18n import LANGS, LANG_LABELS, current_language, set_language, tr
from .support.geo import (
    auto_zoom,
    meters_per_pixel,
    stitched_bounds_meters,
    tile_range,
)
from .support.zones import (
    normalize_zone,
    segment_intersects_zone,
    zone_altitude_overlaps,
    zone_blocks_task,
    zone_boundary_distance_xy,
    zone_contains,
    zone_label,
)
from .support.scenario_store import (
    build_scenario_payload,
    load_scenario,
    save_scenario,
)
from episode_patterns import (
    build_area_search_play,
    build_circle_waypoints,
    build_converge_play,
    build_figure8_waypoints,
    build_forward_backward_waypoints,
    build_hover_waypoints,
    build_line_waypoints,
    build_perimeter_patrol_play,
    build_rectangle_waypoints,
    pattern_names_for_vehicle,
)
from task_algorithms.registry import (
    get_algorithm,
    get_algorithm_default_options,
    get_unavailable_algorithms,
    list_algorithm_names,
)
from dataclasses import replace as dataclass_replace

from task_costs import VEHICLE_SPEED_MPS, path_schedule, route_score
from task_models import AllocationProblem, AllocationResult, Task, VehicleInfo
from task_to_episode import build_episodes_from_allocation


def qt_attr(owner, group_name, attr_name):
    group = getattr(owner, group_name, None)
    if group is not None:
        return getattr(group, attr_name)
    return getattr(owner, attr_name)


ALIGN_CENTER = qt_attr(Qt, "AlignmentFlag", "AlignCenter")
ALIGN_LEFT = qt_attr(Qt, "AlignmentFlag", "AlignLeft")
ALIGN_RIGHT = qt_attr(Qt, "AlignmentFlag", "AlignRight")
ALIGN_VCENTER = qt_attr(Qt, "AlignmentFlag", "AlignVCenter")
LEFT_BUTTON = qt_attr(Qt, "MouseButton", "LeftButton")
RIGHT_BUTTON = qt_attr(Qt, "MouseButton", "RightButton")
MIDDLE_BUTTON = qt_attr(Qt, "MouseButton", "MiddleButton")
DASH_LINE = qt_attr(Qt, "PenStyle", "DashLine")
NO_PEN = qt_attr(Qt, "PenStyle", "NoPen")
WA_STYLED_BACKGROUND = qt_attr(Qt, "WidgetAttribute", "WA_StyledBackground")


ZONE_KIND_LABELS = {"keep_out": "금지구역", "keep_in": "운용구역"}
ZONE_SHAPE_LABELS = {"polygon": "다각형", "circle": "원형"}
PLAY_LABELS = {"area_search": "영역 수색", "perimeter": "경계 순찰", "converge": "동시 도착"}
BASEMAP_LABELS = {"esri": "위성 (Esri)", "osm": "도로 (OSM)", "offline": "오프라인 이미지"}
BASEMAP_TILE_URLS = {
    "esri": (
        "https://server.arcgisonline.com/ArcGIS/rest/services/"
        "World_Imagery/MapServer/tile/{z}/{y}/{x}"
    ),
    "osm": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
}
BASEMAP_ATTRIBUTION = {
    "esri": "© Esri, Maxar, Earthstar Geographics",
    "osm": "© OpenStreetMap contributors",
    "offline": "",
}
BASEMAP_CACHE_DIR = os.path.expanduser("~/.cache/realgazebo_tiles")
BASEMAP_MAX_TILES = 144


def fetch_basemap(settings):
    """Download (cache-first) and stitch Web Mercator tiles for the settings.

    Runs in a worker thread. Returns (QImage, bounds, attribution) or raises.
    settings: {source, lat, lon, radius_m}.
    """
    import urllib.request

    source = str(settings.get("source", "esri"))
    lat = float(settings["lat"])
    lon = float(settings["lon"])
    radius = max(100.0, float(settings.get("radius_m", 1500.0)))
    url_template = BASEMAP_TILE_URLS[source]

    zoom = auto_zoom(radius, lat)
    while zoom > 3:
        x0, y0, x1, y1 = tile_range(lat, lon, radius, zoom)
        if (x1 - x0 + 1) * (y1 - y0 + 1) <= BASEMAP_MAX_TILES:
            break
        zoom -= 1
    x0, y0, x1, y1 = tile_range(lat, lon, radius, zoom)

    columns = x1 - x0 + 1
    rows = y1 - y0 + 1
    from realgazebo_gui.support.geo import TILE_SIZE  # local import keeps top clean

    image = QImage(columns * TILE_SIZE, rows * TILE_SIZE, QImage.Format.Format_RGB32
                   if hasattr(QImage, "Format") else QImage.Format_RGB32)
    image.fill(QColor("#20242B"))
    painter = QPainter(image)
    failures = 0
    for tile_x in range(x0, x1 + 1):
        for tile_y in range(y0, y1 + 1):
            cache_path = os.path.join(BASEMAP_CACHE_DIR, source, str(zoom), str(tile_x))
            cache_file = os.path.join(cache_path, f"{tile_y}.png")
            data = None
            if os.path.exists(cache_file):
                with open(cache_file, "rb") as handle:
                    data = handle.read()
            else:
                try:
                    request = urllib.request.Request(
                        url_template.format(z=zoom, x=tile_x, y=tile_y),
                        headers={"User-Agent": "RealGazeboGUI/1.0 (research sim console)"},
                    )
                    data = urllib.request.urlopen(request, timeout=20).read()
                    os.makedirs(cache_path, exist_ok=True)
                    with open(cache_file, "wb") as handle:
                        handle.write(data)
                except Exception:
                    failures += 1
                    continue
            tile_image = QImage()
            if data and tile_image.loadFromData(data):
                painter.drawImage((tile_x - x0) * TILE_SIZE, (tile_y - y0) * TILE_SIZE, tile_image)
    painter.end()
    total = columns * rows
    if failures >= total:
        raise RuntimeError("타일을 하나도 받지 못했습니다. 네트워크 연결을 확인하세요.")

    bounds = stitched_bounds_meters(lat, lon, x0, y0, x1, y1, zoom)
    note = f" ({failures}/{total} 타일 실패)" if failures else ""
    return image, bounds, BASEMAP_ATTRIBUTION.get(source, "") + note


def zone_display_name(zone):
    name = str(zone.get("name") or "").strip()
    return name or f"Z{zone.get('zone_id', '?')}"


def retranslate_label_maps():
    """Rewrite the Korean label maps (and their reverse code maps) into the
    active language. Must run BEFORE any widget is constructed so that combo
    items and the comparisons against these maps stay consistent."""
    if current_language() == "ko":
        return
    for mapping in (
        VEHICLE_STATE_LABELS,
        TASK_STATUS_LABELS,
        RULE_EFFECT_LABELS,
        ZONE_KIND_LABELS,
        ZONE_SHAPE_LABELS,
        PLAY_LABELS,
        BASEMAP_LABELS,
    ):
        for key in list(mapping):
            mapping[key] = tr(mapping[key])
    VEHICLE_STATE_CODES.clear()
    VEHICLE_STATE_CODES.update({label: code for code, label in VEHICLE_STATE_LABELS.items()})
    TASK_STATUS_CODES.clear()
    TASK_STATUS_CODES.update({label: code for code, label in TASK_STATUS_LABELS.items()})
    RULE_EFFECT_CODES.clear()
    RULE_EFFECT_CODES.update({label: code for code, label in RULE_EFFECT_LABELS.items()})
    for rule in DEFAULT_RULES.values():
        rule["name"] = tr(rule["name"])
    translated_theme = {tr(label): name for label, name in THEME_LABELS.items()}
    THEME_LABELS.clear()
    THEME_LABELS.update(translated_theme)


def translate_widget_tree(root):
    """One-shot translation pass over the static widget chrome (Korean-keyed)."""
    if current_language() == "ko":
        return
    for widget in root.findChildren(QLabel):
        widget.setText(tr(widget.text()))
    for widget in root.findChildren(QPushButton):
        widget.setText(tr(widget.text()))
    for widget in root.findChildren(QCheckBox):
        widget.setText(tr(widget.text()))
    for widget in root.findChildren(QRadioButton):
        widget.setText(tr(widget.text()))
    for widget in root.findChildren(QGroupBox):
        widget.setTitle(tr(widget.title()))
    for widget in root.findChildren(QLineEdit):
        placeholder = widget.placeholderText()
        if placeholder:
            widget.setPlaceholderText(tr(placeholder))
    for table in root.findChildren(QTableWidget):
        for column in range(table.columnCount()):
            item = table.horizontalHeaderItem(column)
            if item is not None:
                item.setText(tr(item.text()))
    for tab_widget in root.findChildren(QTabWidget):
        for index in range(tab_widget.count()):
            tab_widget.setTabText(index, tr(tab_widget.tabText(index)))
    try:
        root.setWindowTitle(tr(root.windowTitle()))
    except Exception:
        pass


USER_ROLE = qt_attr(Qt, "ItemDataRole", "UserRole")
SELECT_ROWS = qt_attr(QAbstractItemView, "SelectionBehavior", "SelectRows")
SINGLE_SELECTION = qt_attr(QAbstractItemView, "SelectionMode", "SingleSelection")
EXTENDED_SELECTION = qt_attr(QAbstractItemView, "SelectionMode", "ExtendedSelection")
MERGED_CHANNELS = qt_attr(QProcess, "ProcessChannelMode", "MergedChannels")
ANTIALIASING = qt_attr(QPainter, "RenderHint", "Antialiasing")
HEADER_STRETCH = qt_attr(QHeaderView, "ResizeMode", "Stretch")
HEADER_RESIZE_TO_CONTENTS = qt_attr(QHeaderView, "ResizeMode", "ResizeToContents")
ACCEPTED = qt_attr(QDialog, "DialogCode", "Accepted")
TEXT_CURSOR_END = qt_attr(QTextCursor, "MoveOperation", "End")
try:
    DIALOG_OK = QDialogButtonBox.StandardButton.Ok
    DIALOG_CANCEL = QDialogButtonBox.StandardButton.Cancel
except AttributeError:
    DIALOG_OK = QDialogButtonBox.Ok
    DIALOG_CANCEL = QDialogButtonBox.Cancel


TASK_STATUS_LABELS = {
    "pending": "대기",
    "assigned": "배정",
    "in_progress": "진행",
    "done": "완료",
    "failed": "실패",
}
TASK_STATUS_CODES = {label: code for code, label in TASK_STATUS_LABELS.items()}
VEHICLE_STATE_LABELS = {
    "active": "정상",
    "stale": "지연",
    "low_battery": "저배터리",
    "failed": "실패",
    "disabled": "제외",
    "lost": "신호 없음",
}
VEHICLE_STATE_CODES = {label: code for code, label in VEHICLE_STATE_LABELS.items()}
INACTIVE_VEHICLE_STATES = {"low_battery", "failed", "disabled", "lost", "stale"}
BATTERY_LOW_THRESHOLD = 0.25
FONT_SCALE_OPTIONS = {
    "1x": 1.0,
    "1.5x": 1.5,
    "2x": 2.0,
    "2.5x": 2.5,
}
DEFAULT_FONT_SCALE_LABEL = "2x"


def app_font_scale():
    app = QApplication.instance()
    if app is None:
        return FONT_SCALE_OPTIONS[DEFAULT_FONT_SCALE_LABEL]
    return float(app.property("font_scale") or FONT_SCALE_OPTIONS[DEFAULT_FONT_SCALE_LABEL])


def task_status_label(value):
    value = str(value or "pending").strip()
    return TASK_STATUS_LABELS.get(value, value if value in TASK_STATUS_CODES else "대기")


def task_status_code(value):
    value = str(value or "pending").strip()
    return TASK_STATUS_CODES.get(value, value if value in TASK_STATUS_LABELS else "pending")


def vehicle_state_label(value):
    value = str(value or "active").strip()
    return VEHICLE_STATE_LABELS.get(value, value if value in VEHICLE_STATE_CODES else "정상")


def vehicle_state_code(value):
    value = str(value or "active").strip()
    return VEHICLE_STATE_CODES.get(value, value if value in VEHICLE_STATE_LABELS else "active")


VEHICLE_COLORS = {
    "x500": QColor("#f2f2f2"),
    "rover_ackermann": QColor("#9b9b9b"),
    "lc_62": QColor("#cfcfcf"),
    "boat": QColor("#777777"),
    "unknown": QColor("#b5b5b5"),
}
AGENT_COLOR_HEX = [
    "#4cc9f0",
    "#f72585",
    "#80ed99",
    "#ffd166",
    "#b388ff",
    "#ff9f1c",
    "#2ec4b6",
    "#ff6b6b",
    "#a3cef1",
    "#caffbf",
    "#f4a261",
    "#e9c46a",
]


def agent_color(vehicle_id):
    try:
        index = (int(vehicle_id) - 1) % len(AGENT_COLOR_HEX)
    except Exception:
        index = 0
    return QColor(AGENT_COLOR_HEX[index])


# Toss-inspired design tokens, dark and light variants.
THEMES = {
    "dark": {
        "bg": "#101013",
        "card": "#17171C",
        "input": "#26262C",
        "hover": "#2E2E36",
        "pressed": "#212129",
        "line": "#26262C",
        "grid": "#1E1E25",
        "axis": "#33333D",
        "text": "#F2F4F6",
        "text2": "#8B95A1",
        "text3": "#4E5968",
        "blue": "#3182F6",
        "blue_hover": "#1B64DA",
        "blue_press": "#1957BE",
        "blue_soft": "#7AB0FF",
        "green": "#2AC769",
        "amber": "#FFB331",
        "red": "#F04452",
        "map_label": "#D7DCE2",
        "on_accent": "#101013",
    },
    "light": {
        "bg": "#F2F4F6",
        "card": "#FFFFFF",
        "input": "#EEF1F4",
        "hover": "#E4E8EC",
        "pressed": "#D8DDE3",
        "line": "#E5E8EB",
        "grid": "#EFF1F4",
        "axis": "#D9DEE4",
        "text": "#191F28",
        "text2": "#6B7684",
        "text3": "#AEB6C0",
        "blue": "#3182F6",
        "blue_hover": "#1B64DA",
        "blue_press": "#1957BE",
        "blue_soft": "#1B64DA",
        "green": "#12A05B",
        "amber": "#C77D0A",
        "red": "#E5384C",
        "map_label": "#3F4854",
        "on_accent": "#14181D",
    },
}
THEME = dict(THEMES["dark"])
THEME_LABELS = {"다크": "dark", "라이트": "light"}
_THEME_STATE = {"name": "dark"}


def set_theme(name):
    name = name if name in THEMES else "dark"
    _THEME_STATE["name"] = name
    THEME.clear()
    THEME.update(THEMES[name])


def current_theme_name():
    return _THEME_STATE["name"]


VEHICLE_STATE_COLOR_KEYS = {
    "active": "green",
    "stale": "amber",
    "low_battery": "amber",
    "failed": "red",
    "lost": "red",
    "disabled": "text2",
}
TASK_STATUS_COLOR_KEYS = {
    "pending": "text2",
    "assigned": "blue",
    "in_progress": "amber",
    "done": "green",
    "failed": "red",
}
SEVERITY_COLOR_KEYS = {"info": "text2", "ok": "green", "warn": "amber", "crit": "red"}


def severity_color(severity):
    return THEME.get(SEVERITY_COLOR_KEYS.get(str(severity), "text2"), THEME["text2"])

PRIMARY_BUTTON_LABELS = {"시뮬레이션 시작", "에피소드 실행", "할당 실행", "할당 결과 실행"}
TONAL_BUTTON_LABELS = {"작업 추가", "단계 추가", "패턴 생성", "상태 모니터 시작", "재할당", "에피소드 생성"}
DANGER_BUTTON_LABELS = {
    "시뮬레이션 중지",
    "에피소드 중지",
    "중지",
    "실행 중지",
    "선택 삭제",
    "선택 항목 삭제",
    "실패 처리",
    "실패",
    "초기화",
}


def vehicle_state_color(value):
    key = VEHICLE_STATE_COLOR_KEYS.get(vehicle_state_code(value), "text")
    return THEME.get(key, THEME["text"])


def task_status_color(value):
    key = TASK_STATUS_COLOR_KEYS.get(task_status_code(value), "text")
    return THEME.get(key, THEME["text"])


def battery_color(remaining):
    if remaining is None:
        return THEME["text"]
    if float(remaining) < BATTERY_LOW_THRESHOLD:
        return THEME["red"]
    if float(remaining) < 0.5:
        return THEME["amber"]
    return THEME["green"]


def mono_font():
    font = QFont()
    try:
        font.setFamilies(["JetBrains Mono", "Cascadia Mono", "Consolas", "DejaVu Sans Mono", "monospace"])
    except AttributeError:
        font.setFamily("monospace")
    font.setPointSize(max(10, int(10 * app_font_scale())))
    return font


CONFIG_PATH = os.path.expanduser("~/.config/realgazebo_gui.json")


def load_app_config():
    try:
        with open(CONFIG_PATH, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def save_app_config(data):
    try:
        os.makedirs(os.path.dirname(CONFIG_PATH), exist_ok=True)
        with open(CONFIG_PATH, "w", encoding="utf-8") as handle:
            json.dump(data, handle, ensure_ascii=False, indent=2)
    except Exception:
        pass


def apply_button_variants(root):
    for button in root.findChildren(QPushButton):
        label = button.text().strip()
        if label in PRIMARY_BUTTON_LABELS:
            button.setProperty("variant", "primary")
        elif label in TONAL_BUTTON_LABELS:
            button.setProperty("variant", "tonal")
        elif label in DANGER_BUTTON_LABELS:
            button.setProperty("variant", "danger")
        else:
            continue
        # Dynamic property changes are ignored by the cached style until repolish.
        button.style().unpolish(button)
        button.style().polish(button)


HELP_TEXTS = {
    "copilot": """코파일럿 탭

목적
- 현재 임무 상황(차량, 작업, 할당, 존, 최근 알림)을 컨텍스트로 Claude에게 질문하는 읽기 전용 자문 패널입니다.
- 코파일럿은 상태를 바꾸지 않습니다. 제안을 읽고 실제 조작은 각 탭의 버튼으로 직접 수행합니다.

준비
1. WSL에 anthropic 패키지가 설치되어 있어야 합니다: python3 -m pip install --user anthropic
2. 환경 변수 ANTHROPIC_API_KEY가 설정되어 있어야 합니다.
   예: ~/.bashrc에 export ANTHROPIC_API_KEY=... 추가 후 새 터미널에서 GUI 실행

활용 예
- "지금 함대 상태 요약해줘"
- "vehicle2가 실패하면 어떤 재할당 대응안이 나을까?"
- "미배정 작업이 왜 생겼는지 설명해줘"

주의
- 질문마다 API 비용이 발생합니다.
- 상황 컨텍스트는 전송 시점의 스냅샷입니다.""",
    "replay": """재생 탭

목적
- 운영 탭에서 기록한 임무(JSONL)를 시간 순서대로 다시 재생하며 사후 분석합니다.

사용 순서
1. 운영 탭에서 '기록 시작'을 누르고 시뮬레이션을 진행합니다.
2. '기록 중지'를 누르면 /tmp/realgazebo_runs/ 아래에 run_*.jsonl 파일이 저장됩니다.
3. 재생 탭에서 '기록 열기'로 파일을 불러옵니다.
4. 슬라이더를 드래그하거나 '재생'을 눌러 지도를 시간축으로 탐색합니다.

화면 구성
- 지도: 기록된 위치·궤적·존·할당이 해당 시각 상태로 재현됩니다.
- 요약: 총 시간, 차량별 이동 거리, 알림 개수를 표시합니다.
- 이벤트 목록: 기록된 알림을 시간순으로 나열합니다. 더블클릭하면 그 시각으로 이동합니다.

활용
- 재할당이 발생한 순간 전후의 함대 위치를 비교할 수 있습니다.
- 알고리즘 실험 런을 보관해 두면 나중에 동일 조건 비교가 가능합니다.""",
    "simulation": """시뮬레이션 탭

목적
- Gazebo/PX4 기반 시뮬레이션 환경을 만들고 실행합니다.
- 작업 할당과 에피소드 실행이 참조할 차량 목록과 초기 위치를 준비합니다.

기본 흐름
1. YAML 자동 생성을 켠 상태에서 기체 타입, 수량, 시작 위치를 설정합니다.
2. 오른쪽 스폰 프리뷰에서 배치가 겹치지 않는지 확인합니다.
3. 필요하면 점을 드래그하거나 더블클릭해서 X/Y/Z/Yaw 값을 직접 수정합니다.
4. 시뮬레이션 시작을 누르면 /tmp/realgazebo_gui.yaml이 생성되고 Docker 컨테이너 안에서 launch 파일이 실행됩니다.
5. 실행 후에는 같은 정보로 spawn manifest가 갱신되어 에피소드/작업 할당 탭에서 차량 목록을 불러올 수 있습니다.
6. 에이전트 상태 패널은 manifest의 차량 수만큼 행을 만들고, 배터리/상태/현재 위치를 실시간으로 갱신합니다.
7. 미리보기 새로고침을 누르면 현재 에이전트 배치가 에피소드 탭과 작업 할당 탭의 지도에도 즉시 반영됩니다.
8. 시뮬레이션 중에는 A1, A2 같은 현재 위치 마커가 ROS 위치 토픽을 따라 실시간으로 움직입니다.

주요 입력
- 실행 소스: 기존 YAML을 직접 선택하거나 화면 설정으로 새 YAML을 만들 수 있습니다.
- PX4 경로: 컨테이너 안에서 사용할 PX4-Autopilot 경로입니다.
- 월드: Gazebo 월드 타입입니다. c-track, flat 등 현재 launch에서 지원하는 값을 선택합니다.
- 언리얼 IP: Unreal 연동이 필요한 경우 호스트 IP를 전달합니다.
- GPU: NVIDIA GPU 옵션을 Docker 실행에 포함합니다.
- Gazebo GUI 표시: 체크하면 Gazebo 화면을 띄우는 실행 모드로 구성합니다.
- single: 같은 타입의 차량 여러 대를 일정 간격으로 배치합니다.
- mixed: x500, rover, boat 등 여러 타입을 lane별로 섞어 배치합니다.

에이전트 상태
- 상태 모니터 시작은 /vehicleN/fmu/out/battery_status, vehicle_status_v1, vehicle_local_position을 구독합니다.
- 배터리는 남은 비율로 표시되며 25% 미만이면 저배터리 상태로 간주합니다.
- 위치는 spawn 위치와 PX4 local position을 합산해 월드 좌표에 가깝게 표시합니다.
- 에이전트마다 고정 색상이 있으며, 현재 위치와 임무 경로가 같은 색으로 표시됩니다.
- 시뮬레이션 시작 후에는 컨테이너와 ROS 토픽이 올라올 시간을 두고 상태 모니터가 자동으로 시작됩니다.

주의사항
- Windows PowerShell에서 실행하더라도 실제 명령은 WSL Ubuntu 환경에서 실행하는 것이 안정적입니다.
- 차량이 겹치거나 너무 가까우면 초기 충돌, 센서 간섭, 경로 계획 실패가 발생할 수 있습니다.
- 시뮬레이션을 다시 시작하기 전에는 이전 컨테이너가 남아 있지 않은지 시스템 탭에서 확인하는 것이 좋습니다.
- 작업 할당 탭은 현재 manifest를 기준으로 차량을 읽으므로, 배치를 바꾼 뒤에는 시뮬레이션을 한 번 시작하거나 manifest를 갱신해야 합니다.

카나리 스폰
- 카나리 스폰을 켜면 첫 번째 차량 1대만 먼저 띄웁니다.
- 상태 모니터로 텔레메트리를 확인한 뒤 카나리를 끄고 전체 함대를 시작하세요.
- 10대 규모의 깨진 런으로 시간을 낭비하는 것을 막아 줍니다.""",
    "episode": """에피소드 탭

목적
- 차량별 이동 명령을 시간 순서대로 작성하고 episode_runner.py로 실행합니다.
- 작업 할당 결과를 실제 waypoint 시나리오로 바꾼 뒤 검증하는 탭입니다.

기본 흐름
1. 차량 새로고침으로 현재 spawn manifest의 차량 목록을 불러옵니다.
2. 차량 ID와 모드를 선택하고 위치 또는 로버 명령값을 입력합니다.
3. 단계 추가를 눌러 테이블에 명령을 쌓습니다.
4. 필요하면 패턴 생성으로 반복 경로를 자동 작성합니다.
5. 에피소드 실행을 누르면 JSON이 생성되고 episode_runner.py가 실행됩니다.

맵 기반 작성
- 시뮬레이션 탭의 현재 에이전트 배치가 지도에 vehicle1, vehicle2 형태로 표시됩니다.
- 웨이포인트 편집을 켜면 지도 더블클릭으로 현재 선택 차량의 waypoint를 추가합니다.
- waypoint 점을 드래그하면 테이블의 X/Y 좌표가 같이 바뀝니다.
- 스폰 위치 사용은 현재 선택 차량의 초기 위치를 X/Y/Yaw 입력값으로 가져옵니다.
- 차량별 waypoint 경로는 에이전트 번호별 색상으로 표시됩니다.

모드 설명
- position: x500, lc_62, boat처럼 위치 목표를 받을 수 있는 차량에 사용합니다. X/Y는 월드 좌표이고 Z는 위쪽 방향 고도입니다.
- rover_direct: rover_ackermann처럼 속도와 조향을 직접 보내는 차량에 사용합니다. X/Y/Z/Yaw는 사용하지 않고 속도, 조향, 유지 시간이 중요합니다.

패턴 생성
- hover: 한 위치에서 유지하는 짧은 검증용 패턴입니다.
- circle, figure_8: 항공기 경로 추종과 분산 충돌 회피 확인에 유용합니다.
- line, rectangle: 순찰, 구역 커버리지, 왕복 이동 테스트에 적합합니다.
- forward_backward: 로버 직진/후진 제어 확인에 적합합니다.

저장과 재현
- JSON 내보내기로 실험 시나리오를 저장하면 같은 조건을 다시 실행할 수 있습니다.
- JSON 가져오기는 이전 실험 또는 작업 할당 결과를 다시 불러올 때 사용합니다.
- 자동 종료를 켜면 에피소드 종료 후 실행 프로세스를 정리합니다.

주의사항
- 에피소드 실행 전에 시뮬레이션 컨테이너와 ROS/Gazebo 환경이 살아 있어야 합니다.
- 여러 차량이 같은 시간대에 같은 위치를 향하면 충돌 가능성이 커집니다.
- hold 시간이 너무 짧으면 도달 전에 다음 단계로 넘어가 결과가 불안정해질 수 있습니다.

도착 판정
- '도착 판정'이 켜져 있으면(기본값) waypoint에 실제로 도착(차종별 수용 반경)해야 유지 시간이 시작됩니다.
- '도착 제한(초)' 안에 도착하지 못하면 경고 후 다음 waypoint로 넘어갑니다. 0이면 제한 없음.
- 끄면 기존의 시간 기반 진행(--legacy-hold)을 사용합니다.

팀 플레이
- 팀 플레이는 함대 전체에 임무를 한 번에 분배합니다. 기존 단계를 교체합니다.
- 영역 수색: 중심/너비/높이 영역을 잔디깎기 패턴으로 나눠 차량별로 스트립을 분배합니다.
- 경계 순찰: 사각 경계를 차량마다 다른 코너에서 시작해 순환합니다.
- 동시 도착: 중심 주변 반지름 링 위에 차량들을 균등 배치합니다.""",
    "allocation": """할당 탭

목적
- 여러 작업을 여러 차량에 분산 배정하고, 그 결과를 에피소드로 변환해 시뮬레이션합니다.
- 알고리즘별 배정 결과, 미할당 작업, 차량별 작업 순서를 비교하는 중심 탭입니다.

기본 흐름
1. 차량 새로고침으로 현재 시뮬레이션 manifest를 읽습니다.
2. 작업 위치 X/Y/Z, 유지 시간, 우선순위, 필요 기체 타입을 입력합니다.
3. 작업 추가로 테이블에 작업을 누적합니다.
4. auction 또는 MURDTAP 알고리즘을 선택합니다.
5. 할당 실행으로 배정 결과를 계산합니다.
6. 에피소드 생성으로 배정 결과를 에피소드 탭의 waypoint로 보냅니다.
7. 할당 결과 실행을 누르면 할당, 에피소드 생성, 실행을 한 번에 수행합니다.
8. 시뮬레이션 중 차량 실패나 저배터리가 생기면 상태 동기화 후 재할당을 눌러 남은 작업을 다시 배정합니다.

작업 입력 의미
- 작업: 작업 ID입니다. 실험 결과를 비교할 때 같은 ID를 유지하는 것이 좋습니다.
- X/Y/Z: 목표 위치입니다. 지상 로버는 위치 제어 대상에서 제외되어 현재는 항공/보트 계열 중심으로 사용합니다.
- 유지: 목표 지점에 도달한 뒤 머무를 시간입니다.
- 우선순위: 알고리즘 비용 계산에서 중요한 작업을 앞세우는 데 사용합니다.
- 필요 기체: 비워 두면 가능한 모든 위치 제어 차량을 후보로 봅니다. 특정 타입을 넣으면 그 타입만 후보로 제한합니다.
- 상태: 대기/배정/진행/완료/실패로 관리합니다. 완료 작업은 재할당 대상에서 제외됩니다.

맵 편집
- 시뮬레이션 탭의 현재 에이전트 배치가 작업 지도에도 표시되어, 작업이 차량 분포에 비해 어디에 있는지 바로 확인할 수 있습니다.
- 맵 편집을 켜면 프리뷰에서 빈 공간을 더블클릭해 작업을 추가할 수 있습니다.
- 작업 점을 드래그하면 테이블의 X/Y 좌표가 즉시 갱신됩니다.
- 작업 테이블의 행을 선택하면 왼쪽 입력 폼으로 값이 로드되고, 선택 수정으로 다시 반영할 수 있습니다.
- 상태 모니터가 실행 중이면 지도에 A1, A2처럼 에이전트 현재 위치도 함께 표시됩니다.
- 할당 후에는 각 작업과 경로가 배정된 에이전트의 색상으로 표시됩니다.

알고리즘
- auction: 비용이 낮은 차량이 작업을 가져가는 단순하고 빠른 기준선입니다.
- MURDTAP: 여러 작업과 차량 제약을 반복적으로 고려하는 비교용 알고리즘입니다.
- 차량당 최대 작업이 0이면 제한 없이 배정합니다. 값을 넣으면 한 차량에 몰리는 현상을 줄일 수 있습니다.
- 옵션 JSON은 알고리즘별 추가 파라미터를 넘길 때 사용합니다. 잘못된 JSON이면 실행 전에 오류가 납니다.

사전 검사와 저장
- 사전 검사는 중복 작업 ID, 잘못된 유지 시간, 너무 가까운 작업, 할당 결과의 시간/거리 충돌 가능성을 확인합니다.
- 시나리오 저장은 작업 목록, 차량 상태, 알고리즘 옵션, 현재 manifest를 하나의 JSON으로 저장합니다.
- 시나리오 열기는 같은 실험 조건을 다시 불러와 알고리즘 비교에 사용합니다.

동적 재할당
- 상태 동기화는 시뮬레이션 탭의 에이전트 상태 패널에서 배터리와 위치를 가져옵니다.
- 실패, 제외, 저배터리, 신호 없음 차량은 새 할당 후보에서 제외합니다.
- 활성 차량은 현재 위치를 시작점으로 사용해 남은 작업을 다시 계산합니다.
- 재할당 후 실행이 켜져 있으면 기존 episode_runner를 중지하고 새 에피소드를 다시 실행합니다.

결과 해석
- 로그에는 차량별 작업 순서, 제외 차량, 미할당 작업이 표시됩니다.
- 미할당 작업이 많으면 차량 수, 필요 기체 조건, 작업 위치, 최대 작업 수 제한을 확인해야 합니다.
- 에피소드 생성 후 에피소드 탭에서 실제 waypoint를 확인하면 알고리즘 결과가 물리적으로 타당한지 검증하기 쉽습니다.

주의사항
- 현재 할당은 manifest에 등록된 위치 제어 가능 차량을 중심으로 계산합니다.
- 실제 비행 시간, 배터리, 통신 지연, 충돌 회피 같은 동적 제약은 아직 제한적으로 반영됩니다.
- 같은 작업 세트를 JSON으로 저장해 두면 알고리즘 변경 전후를 재현 가능하게 비교할 수 있습니다.

알고리즘 선택 가이드
- cbba: 최적 위치 삽입 방식. 대부분의 경우 총거리가 가장 짧습니다. 시간창도 지원합니다.
- auction: 빠른 그리디 기준선. hungarian: 라운드 최적 기준선(갭 계산용). murdtap: 분산 ADMM 비교용.
- 할당 후 결과창의 '기준선 대비 ±N%'로 품질을 즉시 확인할 수 있습니다.

에너지 인지 할당
- '에너지 인지 할당'을 켜면 배터리로 왕복 불가능한 작업은 후보에서 제외됩니다(예비 20% 기준).
- 경로에 누적된 소모량을 반영하므로 여러 작업을 이어 받아도 예산을 넘지 않습니다.

시간창과 도메인
- 작업의 '시작 가능(s)/마감(s)'은 임무 시작 기준 초 단위 시간창입니다. 0은 제한 없음.
- cbba가 차종 속도로 일정을 추정해 마감을 지키도록 방문 순서를 조정합니다.
- '필요 기체'에 공중/지상/수상을 넣으면 해당 도메인의 모든 차종이 후보가 됩니다.

재할당 대응안(COA)
- 재할당을 누르면 전역 재할당 / 국소 수리 / 저순위 축소 3가지 대응안이 지표와 함께 제시됩니다.
- 지표(총거리, 예상 완료, 포기 작업)를 비교해 하나를 선택하면 에피소드까지 자동 갱신됩니다.""",
    "ops": """운영 탭

목적
- 실행 중인 시뮬레이션 전체를 한 화면에서 감시하는 공통작전상황도(COP)입니다.
- 계획 경로, 실시간 위치, 이동 궤적, 작업 할당, 함대 상태, 알림을 통합 표시합니다.

지도 읽는 법
- 색 점: 각 차량의 실시간 위치입니다. 깜빡이는 링은 라이브 신호를 뜻합니다.
- 꼬리처럼 이어지는 선: 차량이 실제로 이동한 궤적입니다. 최근일수록 진하게 표시됩니다.
- 점선: 에피소드의 계획 경로입니다.
- 실선 + 작은 점: 현재 할당된 다음 작업으로의 연결입니다.
- 반투명 마커: 텔레메트리가 지연(3초)되었거나 손실(10초)된 차량입니다.

함대 상태
- 차량별 배터리 바, 상태, 실시간 좌표를 카드로 표시합니다.
- 정상=초록, 지연/저배터리=주황, 실패/신호 없음=빨강입니다.

알림 피드
- 상태 전환(저배터리 진입, 신호 손실, 링크 복구)과 할당 이벤트가 시간순으로 쌓입니다.
- 빨강은 즉시 조치가 필요한 항목입니다.

사용 순서
1. 시뮬레이션 탭에서 시뮬레이션을 시작하면 상태 모니터가 자동으로 연결됩니다.
2. 운영 탭으로 전환해 전체 상황을 감시합니다.
3. 이상 알림이 오면 작업 할당 탭에서 상태 동기화 후 재할당을 실행합니다.

실제 지도
- '실제 지도'에서 위도/경도(기본: 광주과학기술원)와 반경을 지정하면 위성(Esri)·도로(OSM)
  타일을 무료로 내려받아 지도 바닥에 깝니다. 타일은 캐시되어 재실행 시 오프라인에서도 뜹니다.
- 월드 원점(0,0)이 지정 좌표에 고정되므로 드론·궤적·존·작업이 실제 지리에 정합됩니다.
- 네트워크가 없으면 '오프라인 이미지'로 지도 캡처 + 중심 좌표 + 가로폭(m)을 입력하세요.
- 밝기(%)로 오버레이 가독성을 조절하고, '지도 제거'로 격자 화면으로 돌아옵니다.

지도 조작
- 휠: 커서 중심 줌, 우클릭 드래그: 이동, 휠클릭: 화면 맞춤.
- 존 편집을 켜면 다각형(클릭+더블클릭) 또는 원형(중심 클릭 후 반지름 클릭)으로 존을 그립니다.
- 존 관리에서 존별 이름, 종류, 고도 제한(최소~최대 m), 활성/비활성을 편집합니다.
- 고도 제한이 있는 금지구역은 그 고도 범위에서만 침범으로 판정됩니다.
- 금지구역에 일정 거리(기본 5m) 이내로 다가가면 침범 전에 접근 경고가 발생합니다.

기록과 룰
- '기록 시작'은 텔레메트리·알림·할당 결정을 JSONL로 저장하며, 재생 탭에서 다시 볼 수 있습니다.
- '룰 설정'에서 저배터리 임계값과 효과(알림만/실패 표시/실패 표시 후 재할당)를 조정합니다.
- '실패 표시 후 재할당'은 발동 시 대응안(COA) 선택 창을 자동으로 띄웁니다(30초 쿨다운).""",
    "system": """시스템 탭

목적
- 시뮬레이션 실행 상태와 Docker 로그를 빠르게 확인합니다.
- GUI에서 실행한 명령이 실제로 컨테이너 안에서 정상 동작하는지 점검합니다.

기능
- 컨테이너 목록: docker ps를 실행해 현재 떠 있는 컨테이너를 보여줍니다.
- 컨테이너 로그: 상단 공통 설정의 컨테이너 이름을 기준으로 docker logs -f를 실행합니다.
- submodule 상태: px4_msgs 같은 Git submodule이 초기화되어 있는지 확인합니다.

상단 공통 설정
- Docker 사용: 체크하면 에피소드/할당 실행 명령을 컨테이너 안에서 실행하도록 구성합니다.
- 호스트 IP: WSL과 Windows/Unreal 연동에 사용되는 IP를 표시합니다.
- 컨테이너: 실행 중인 RealGazebo Docker 컨테이너 이름입니다.

문제 확인 순서
1. 시뮬레이션이 시작되지 않으면 컨테이너 목록으로 컨테이너가 떠 있는지 확인합니다.
2. 프로세스가 멈춘 것처럼 보이면 컨테이너 로그에서 Gazebo, PX4, ROS launch 오류를 확인합니다.
3. 메시지 타입 오류가 나오면 submodule 상태와 px4_msgs 빌드 상태를 확인합니다.
4. GUI 로그의 명령을 기준으로 같은 명령을 WSL 터미널에서 직접 실행하면 원인을 더 빨리 좁힐 수 있습니다.""",
}


def show_error(parent, title, message):
    QMessageBox.critical(parent, title, str(message))


def show_info(parent, title, message):
    QMessageBox.information(parent, title, str(message))


def exec_dialog(dialog):
    if hasattr(dialog, "exec"):
        return dialog.exec()
    return dialog.exec_()


def show_help(parent, title, help_key):
    dialog = QDialog(parent)
    dialog.setWindowTitle(f"{tr(title)} {tr('도움말')}")
    dialog.resize(760, 640)
    layout = QVBoxLayout(dialog)
    text = QTextEdit(dialog)
    text.setReadOnly(True)
    text.setPlainText(HELP_TEXTS.get(help_key, "등록된 도움말이 없습니다."))
    layout.addWidget(text, 1)
    buttons = QDialogButtonBox(DIALOG_OK)
    ok_button = buttons.button(DIALOG_OK)
    if ok_button is not None:
        ok_button.setText("닫기")
    buttons.accepted.connect(dialog.accept)
    layout.addWidget(buttons)
    exec_dialog(dialog)


def create_page_header(parent, title, help_key):
    header = QWidget(parent)
    layout = QHBoxLayout(header)
    layout.setContentsMargins(2, 2, 2, 10)
    scale = app_font_scale()
    title_label = QLabel(title)
    title_label.setObjectName("pageTitle")
    title_font = QFont()
    title_font.setPixelSize(max(18, int(15 * scale)))
    title_font.setBold(True)
    title_label.setFont(title_font)
    help_button = QPushButton("?")
    help_button.setObjectName("helpButton")
    size = max(30, int(16 * scale))
    help_button.setFixedSize(size, size)
    help_button.setToolTip("이 페이지 설명 보기")
    help_button.clicked.connect(lambda: show_help(parent, title, help_key))
    layout.addWidget(title_label)
    layout.addStretch(1)
    layout.addWidget(help_button)
    return header


def make_int_spin(value=0, minimum=0, maximum=999, step=1):
    box = QSpinBox()
    box.setRange(int(minimum), int(maximum))
    box.setSingleStep(int(step))
    box.setValue(int(value))
    return box


def make_double_spin(value=0.0, minimum=-100000.0, maximum=100000.0, step=1.0, decimals=3):
    box = QDoubleSpinBox()
    box.setRange(float(minimum), float(maximum))
    box.setSingleStep(float(step))
    box.setDecimals(int(decimals))
    box.setValue(float(value))
    return box


def make_combo(values, current=None):
    combo = QComboBox()
    combo.addItems([str(value) for value in values])
    if current is not None:
        index = combo.findText(str(current))
        if index >= 0:
            combo.setCurrentIndex(index)
    return combo


def configure_table(table: QTableWidget, stretch_last=True):
    table.setSelectionBehavior(SELECT_ROWS)
    table.setSelectionMode(EXTENDED_SELECTION)
    table.setAlternatingRowColors(False)
    table.setShowGrid(False)
    table.verticalHeader().setVisible(False)
    header = table.horizontalHeader()
    header.setHighlightSections(False)
    header.setSectionResizeMode(HEADER_STRETCH)
    if stretch_last:
        header.setStretchLastSection(True)
    return table


class CommandLog(QWidget):
    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.processes = []
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        header = QHBoxLayout()
        title_label = QLabel(title)
        title_label.setObjectName("panelTitle")
        header.addWidget(title_label)
        header.addStretch(1)
        clear_btn = QPushButton("지우기")
        clear_btn.clicked.connect(self.clear)
        stop_btn = QPushButton("실행 중지")
        stop_btn.clicked.connect(self.stop_processes)
        header.addWidget(stop_btn)
        header.addWidget(clear_btn)
        layout.addLayout(header)

        self.text = QTextEdit()
        self.text.setReadOnly(True)
        self.text.setFont(mono_font())
        layout.addWidget(self.text)

    def append(self, line):
        self.text.append(str(line))

    def clear(self):
        self.text.clear()

    def run(self, command):
        command = str(command).strip()
        if not command:
            return
        self.append(f"$ {command}")
        process = QProcess(self)
        process.setProgram("/bin/bash")
        process.setArguments(["-lc", command])
        process.setProcessChannelMode(MERGED_CHANNELS)
        process.readyReadStandardOutput.connect(lambda proc=process: self._read_process(proc))
        process.finished.connect(lambda code, status, proc=process: self._finished(proc, code, status))
        self.processes.append(process)
        process.start()

    def _read_process(self, process):
        data = bytes(process.readAllStandardOutput()).decode(errors="replace")
        if data:
            self.text.moveCursor(TEXT_CURSOR_END)
            self.text.insertPlainText(data)
            self.text.moveCursor(TEXT_CURSOR_END)

    def _finished(self, process, code, _status):
        self.append(f"[exit {code}]")
        if process in self.processes:
            self.processes.remove(process)
        process.deleteLater()

    def stop_processes(self):
        for process in list(self.processes):
            process.terminate()

    def refresh_font(self):
        self.text.setFont(mono_font())


class AgentStatusPanel(QWidget):
    statusesChanged = Signal(dict)
    COLUMNS = ["차량", "타입", "상태", "배터리", "Nav", "X", "Y", "Z", "최근"]

    def __init__(self, shared, parent=None):
        super().__init__(parent)
        self.shared = shared
        self.registry = {}
        self.statuses = {}
        self.process = None
        self.buffer = ""

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        header = QHBoxLayout()
        title_label = QLabel("에이전트 상태")
        title_label.setObjectName("panelTitle")
        header.addWidget(title_label)
        header.addStretch(1)
        refresh = QPushButton("차량 새로고침")
        refresh.clicked.connect(self.refresh_vehicles)
        start = QPushButton("상태 모니터 시작")
        start.clicked.connect(self.start_monitor)
        stop = QPushButton("중지")
        stop.clicked.connect(self.stop_monitor)
        header.addWidget(refresh)
        header.addWidget(start)
        header.addWidget(stop)
        layout.addLayout(header)

        self.table = QTableWidget(0, len(self.COLUMNS))
        self.table.setHorizontalHeaderLabels(self.COLUMNS)
        configure_table(self.table)
        self.table.setSelectionMode(SINGLE_SELECTION)
        layout.addWidget(self.table)

        self.message = QLabel("대기 중")
        self.message.setObjectName("mutedLabel")
        layout.addWidget(self.message)
        self.tick = QTimer(self)
        self.tick.timeout.connect(self.update_table)
        self.tick.start(1000)
        self.refresh_vehicles()

    def refresh_vehicles(self):
        try:
            self.registry = backend.load_current_spawn_manifest()
        except Exception:
            self.registry = {}
        for vehicle_id in self.registry:
            self.statuses.setdefault(int(vehicle_id), {"vehicle_id": int(vehicle_id), "state": "active"})
        self.update_table()
        self.statusesChanged.emit(self.get_statuses())

    def get_statuses(self):
        return {int(k): dict(v) for k, v in self.statuses.items()}

    def start_monitor(self):
        self.refresh_vehicles()
        vehicle_ids = sorted(int(k) for k in self.registry)
        if not vehicle_ids:
            self.message.setText("현재 manifest에 차량이 없습니다.")
            return
        self.stop_monitor()
        try:
            command = backend.build_agent_status_command(
                vehicle_ids,
                self.shared.use_docker(),
                self.shared.container_name(),
                interval=0.5,
            )
        except Exception as exc:
            self.message.setText(f"상태 모니터 시작 실패: {exc}")
            return
        self.buffer = ""
        process = QProcess(self)
        process.setProgram("/bin/bash")
        process.setArguments(["-lc", command])
        process.setProcessChannelMode(MERGED_CHANNELS)
        process.readyReadStandardOutput.connect(lambda proc=process: self._read_process(proc))
        process.finished.connect(lambda code, _status, proc=process: self._finished(proc, code))
        self.process = process
        self.message.setText("상태 모니터 실행 중")
        process.start()

    def stop_monitor(self):
        if self.process is not None:
            self.process.terminate()
            self.process = None
        self.message.setText("상태 모니터 중지")

    def _finished(self, process, code):
        if process is not self.process:
            process.deleteLater()
            return
        self.message.setText(f"상태 모니터 종료: {code}")
        self.process = None
        process.deleteLater()

    def _read_process(self, process):
        if process is not self.process:
            return
        data = bytes(process.readAllStandardOutput()).decode(errors="replace")
        if not data:
            return
        self.buffer += data
        while "\n" in self.buffer:
            line, self.buffer = self.buffer.split("\n", 1)
            self._handle_line(line.strip())

    def _handle_line(self, line):
        if not line:
            return
        try:
            payload = json.loads(line)
        except Exception:
            self.message.setText(line[-160:])
            return
        if payload.get("type") == "error":
            self.message.setText(str(payload.get("message", "상태 모니터 오류")))
            return
        if payload.get("type") != "snapshot":
            return
        for vehicle_id, status in (payload.get("vehicles") or {}).items():
            vid = int(vehicle_id)
            merged = self.statuses.get(vid, {"vehicle_id": vid})
            merged.update(status)
            merged["state"] = self._derive_state(merged)
            entry = self.registry.get(vid, {})
            if merged.get("local_x") is not None and merged.get("local_y") is not None:
                # PX4 local is NED (x=north, y=east), world is ENU (x=east, y=north).
                merged["world_x"] = float(entry.get("spawn_x", 0.0)) + float(merged["local_y"])
                merged["world_y"] = float(entry.get("spawn_y", 0.0)) + float(merged["local_x"])
            if merged.get("local_z") is not None:
                merged["world_z"] = float(entry.get("spawn_z", 0.0)) - float(merged["local_z"])
            self.statuses[vid] = merged
        self.update_table()
        self.statusesChanged.emit(self.get_statuses())

    def _derive_state(self, status):
        link = str(status.get("link_state", "") or "")
        if link == "lost" or (not link and status.get("stale")):
            return "lost"
        remaining = status.get("battery_remaining")
        if remaining is not None and float(remaining) < BATTERY_LOW_THRESHOLD:
            return "low_battery"
        if link == "stale":
            return "stale"
        return "active"

    def update_table(self):
        vehicle_ids = sorted(set(self.registry) | set(self.statuses))
        self.table.setRowCount(len(vehicle_ids))
        now = time.time()
        for row, vehicle_id in enumerate(vehicle_ids):
            entry = self.registry.get(vehicle_id, {})
            status = self.statuses.get(vehicle_id, {})
            remaining = status.get("battery_remaining")
            battery = "-" if remaining is None else f"{float(remaining) * 100.0:.0f}%"
            nav = "-" if status.get("nav_state") is None else str(status.get("nav_state"))
            x = status.get("world_x")
            y = status.get("world_y")
            z = status.get("world_z")
            last_candidates = [
                status.get("last_battery", 0.0),
                status.get("last_status", 0.0),
                status.get("last_position", 0.0),
            ]
            last = max(float(value or 0.0) for value in last_candidates)
            age = "-" if not last else f"{max(0.0, now - last):.1f}s"
            values = [
                f"vehicle{vehicle_id}",
                entry.get("vehicle_type", "unknown"),
                vehicle_state_label(status.get("state", "active")),
                battery,
                nav,
                "-" if x is None else f"{float(x):.2f}",
                "-" if y is None else f"{float(y):.2f}",
                "-" if z is None else f"{float(z):.2f}",
                age,
            ]
            for col, value in enumerate(values):
                item = QTableWidgetItem(str(value))
                if col == 2:
                    item.setForeground(QColor(vehicle_state_color(status.get("state", "active"))))
                elif col == 3 and remaining is not None:
                    item.setForeground(QColor(battery_color(remaining)))
                self.table.setItem(row, col, item)


class SpawnEditDialog(QDialog):
    def __init__(self, entry, parent=None):
        super().__init__(parent)
        self.setWindowTitle("스폰 위치 편집")
        self.type_combo = make_combo(backend.SUPPORTED_VEHICLES, entry.get("vehicle_type", "x500"))
        self.x_spin = make_double_spin(entry.get("spawn_x", 0.0), step=0.5)
        self.y_spin = make_double_spin(entry.get("spawn_y", 0.0), step=0.5)
        self.z_spin = make_double_spin(entry.get("spawn_z", 0.0), step=0.5)
        self.yaw_spin = make_double_spin(entry.get("yaw", 0.0), minimum=-math.tau, maximum=math.tau, step=0.1)

        form = QFormLayout()
        form.addRow("기체 타입", self.type_combo)
        form.addRow("X", self.x_spin)
        form.addRow("Y", self.y_spin)
        form.addRow("Z", self.z_spin)
        form.addRow("Yaw", self.yaw_spin)

        buttons = QDialogButtonBox(DIALOG_OK | DIALOG_CANCEL)
        ok_button = buttons.button(DIALOG_OK)
        cancel_button = buttons.button(DIALOG_CANCEL)
        if ok_button:
            ok_button.setText("저장")
            ok_button.setProperty("variant", "primary")
        if cancel_button:
            cancel_button.setText("취소")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)

        layout = QVBoxLayout(self)
        layout.addLayout(form)
        layout.addWidget(buttons)
        translate_widget_tree(self)

    def entry(self):
        return {
            "vehicle_type": self.type_combo.currentText(),
            "spawn_x": self.x_spin.value(),
            "spawn_y": self.y_spin.value(),
            "spawn_z": self.z_spin.value(),
            "yaw": self.yaw_spin.value(),
        }


class MapPreview(QWidget):
    entriesChanged = Signal()
    editRequested = Signal(int)
    taskAdded = Signal(float, float)
    taskMoved = Signal(int, float, float)
    waypointAdded = Signal(float, float)
    waypointMoved = Signal(int, int, float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.entries = []
        self.episodes = {}
        self.registry = {}
        self.tasks = []
        self.zones = []
        self.agent_statuses = {}
        self.task_editing = False
        self.waypoint_editing = False
        self.drag_index = None
        self.drag_task_id = None
        self.drag_waypoint = None
        self.transform = None
        self.view_zoom = 1.0
        self.view_pan = (0.0, 0.0)
        self._fit_center = (0.0, 0.0)
        self._pan_drag = None
        self.base_map = None
        self.base_map_bounds = None
        self.base_map_opacity = 0.65
        self.base_map_attribution = ""
        self.setMinimumHeight(300)
        self.setMouseTracking(True)

    def set_base_map(self, payload):
        if not payload:
            self.base_map = None
            self.base_map_bounds = None
            self.base_map_attribution = ""
        else:
            self.base_map = payload.get("image")
            self.base_map_bounds = payload.get("bounds")
            self.base_map_opacity = float(payload.get("opacity", 0.65))
            self.base_map_attribution = str(payload.get("attribution", ""))
        self.update()

    def _draw_base_map(self, painter):
        if self.base_map is None or self.base_map_bounds is None or not self.transform:
            return
        min_x, min_y, max_x, max_y = self.base_map_bounds
        target = QRectF(
            self.world_to_screen(min_x, max_y),
            self.world_to_screen(max_x, min_y),
        )
        painter.setOpacity(max(0.1, min(1.0, float(self.base_map_opacity))))
        painter.drawImage(target, self.base_map)
        painter.setOpacity(1.0)
        if self.base_map_attribution:
            painter.setFont(QFont("Pretendard", max(7, int(6 * app_font_scale()))))
            painter.setPen(QColor(THEME["text3"]))
            painter.drawText(QPointF(10, self.height() - 8), self.base_map_attribution)

    def set_zones(self, zones):
        normalized = []
        for index, zone in enumerate(zones or []):
            cleaned = normalize_zone(zone, fallback_id=index + 1)
            if cleaned is not None:
                normalized.append(cleaned)
        self.zones = normalized
        self.update()

    def reset_view(self):
        self.view_zoom = 1.0
        self.view_pan = (0.0, 0.0)
        self.update()

    def set_spawn_entries(self, entries):
        self.entries = [dict(entry) for entry in entries]
        self.episodes = {}
        self.tasks = []
        self.update()

    def set_mission(self, episodes, registry, tasks=None):
        self.entries = []
        self.episodes = {int(k): list(v) for k, v in (episodes or {}).items()}
        self.registry = {int(k): dict(v) for k, v in (registry or {}).items()}
        self.tasks = list(tasks or [])
        self.update()

    def set_task_editing(self, enabled):
        self.task_editing = bool(enabled)
        if self.task_editing:
            self.waypoint_editing = False
        self._update_tooltip()

    def set_waypoint_editing(self, enabled):
        self.waypoint_editing = bool(enabled)
        if self.waypoint_editing:
            self.task_editing = False
        self._update_tooltip()

    def _update_tooltip(self):
        if self.task_editing:
            self.setToolTip("더블클릭으로 작업 추가, 작업 점 드래그로 이동")
        elif self.waypoint_editing:
            self.setToolTip("더블클릭으로 waypoint 추가, waypoint 점 드래그로 이동")
        else:
            self.setToolTip("")

    def set_agent_statuses(self, statuses):
        self.agent_statuses = {int(k): dict(v) for k, v in (statuses or {}).items()}
        self.update()

    def _points(self):
        points = []
        for index, entry in enumerate(self.entries):
            points.append(("spawn", index, float(entry["spawn_x"]), float(entry["spawn_y"]), entry))
        for vehicle_id, entry in sorted(self.registry.items()):
            points.append(("vehicle", int(vehicle_id), float(entry.get("spawn_x", 0.0)), float(entry.get("spawn_y", 0.0)), entry))
        for vehicle_id, steps in self.episodes.items():
            for step_index, step in enumerate(steps):
                points.append(("step", (vehicle_id, step_index), float(step.get("x", 0.0)), float(step.get("y", 0.0)), step))
        for task in self.tasks:
            points.append(("task", int(task.get("task_id", 0)), float(task.get("x", 0.0)), float(task.get("y", 0.0)), task))
        for vehicle_id, status in self.agent_statuses.items():
            if status.get("world_x") is None or status.get("world_y") is None:
                continue
            points.append(("agent", int(vehicle_id), float(status["world_x"]), float(status["world_y"]), status))
        return points

    def _build_transform(self):
        points = self._points()
        if not points and not self.zones and self.base_map is None:
            self.transform = None
            return
        xs = [p[2] for p in points] + [0.0]
        ys = [p[3] for p in points] + [0.0]
        for zone in self.zones:
            if str(zone.get("shape")) == "circle" and zone.get("center"):
                center_x, center_y = zone["center"]
                radius = float(zone.get("radius", 0.0))
                xs.extend([center_x - radius, center_x + radius])
                ys.extend([center_y - radius, center_y + radius])
            else:
                for zone_x, zone_y in zone.get("points", []):
                    xs.append(float(zone_x))
                    ys.append(float(zone_y))
        if self.base_map is not None and self.base_map_bounds is not None:
            xs.extend([self.base_map_bounds[0], self.base_map_bounds[2]])
            ys.extend([self.base_map_bounds[1], self.base_map_bounds[3]])
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        if abs(max_x - min_x) < 1e-6:
            min_x -= 1.0
            max_x += 1.0
        if abs(max_y - min_y) < 1e-6:
            min_y -= 1.0
            max_y += 1.0
        pad_x = max(3.0, (max_x - min_x) * 0.15)
        pad_y = max(3.0, (max_y - min_y) * 0.15)
        min_x -= pad_x
        max_x += pad_x
        min_y -= pad_y
        max_y += pad_y
        # Apply user zoom/pan around the fitted center.
        fit_cx = (min_x + max_x) / 2.0
        fit_cy = (min_y + max_y) / 2.0
        self._fit_center = (fit_cx, fit_cy)
        cx = fit_cx - self.view_pan[0]
        cy = fit_cy - self.view_pan[1]
        half_w = (max_x - min_x) / (2.0 * self.view_zoom)
        half_h = (max_y - min_y) / (2.0 * self.view_zoom)
        min_x, max_x = cx - half_w, cx + half_w
        min_y, max_y = cy - half_h, cy + half_h
        margin = 34.0
        w = max(1.0, self.width() - 2.0 * margin)
        h = max(1.0, self.height() - 2.0 * margin)
        scale = min(w / (max_x - min_x), h / (max_y - min_y))
        self.transform = {
            "min_x": min_x,
            "min_y": min_y,
            "max_x": max_x,
            "max_y": max_y,
            "scale": scale,
            "margin": margin,
        }

    def world_to_screen(self, x, y):
        if not self.transform:
            return QPointF(0, 0)
        t = self.transform
        sx = t["margin"] + (float(x) - t["min_x"]) * t["scale"]
        sy = self.height() - t["margin"] - (float(y) - t["min_y"]) * t["scale"]
        return QPointF(sx, sy)

    def screen_to_world(self, point):
        if not self.transform:
            return 0.0, 0.0
        t = self.transform
        x = t["min_x"] + ((point.x() - t["margin"]) / t["scale"])
        y = t["min_y"] + ((self.height() - t["margin"] - point.y()) / t["scale"])
        return x, y

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(ANTIALIASING, True)
        painter.setPen(NO_PEN)
        painter.setBrush(QColor(THEME["card"]))
        painter.drawRoundedRect(QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5), 14, 14)
        self._build_transform()

        if not self.transform:
            painter.setPen(QColor(THEME["text2"]))
            painter.drawText(self.rect(), ALIGN_CENTER, "표시할 데이터가 없습니다")
            return

        self._draw_base_map(painter)
        if self.base_map is None:
            self._draw_grid(painter)
        self._draw_axes(painter)
        self._draw_zones(painter)
        self._draw_extra_underlay(painter)
        self._draw_mission_paths(painter)
        self._draw_extra_overlay(painter)
        self._draw_points(painter)
        self._draw_extra_top(painter)

    def _draw_zones(self, painter):
        painter.setFont(QFont("Pretendard", max(9, int(8 * app_font_scale()))))
        for zone in self.zones:
            keep_out = str(zone.get("kind", "keep_out")) == "keep_out"
            enabled = bool(zone.get("enabled", True))
            base = QColor(THEME["red"] if keep_out else THEME["blue"])
            fill = QColor(base)
            fill.setAlpha(34 if enabled else 12)
            border = QColor(base)
            border.setAlpha(170 if enabled else 70)
            pen = QPen(border, 2)
            pen.setStyle(DASH_LINE)
            painter.setPen(pen)
            painter.setBrush(fill)
            if str(zone.get("shape")) == "circle" and zone.get("center"):
                center = self.world_to_screen(float(zone["center"][0]), float(zone["center"][1]))
                radius_px = float(zone.get("radius", 0.0)) * self.transform["scale"]
                painter.drawEllipse(center, radius_px, radius_px)
                label_point = QPointF(center.x() - radius_px * 0.5, center.y())
            else:
                points = zone.get("points") or []
                if len(points) < 3:
                    continue
                polygon = QPolygonF([self.world_to_screen(float(x), float(y)) for x, y in points])
                painter.drawPolygon(polygon)
                label_point = QPointF(
                    sum(p.x() for p in polygon) / len(polygon),
                    sum(p.y() for p in polygon) / len(polygon),
                )
            painter.setPen(border)
            painter.drawText(label_point, zone_label(zone, ZONE_KIND_LABELS))

    def _draw_extra_underlay(self, painter):
        pass

    def _draw_extra_overlay(self, painter):
        pass

    def _draw_extra_top(self, painter):
        pass

    def _draw_grid(self, painter):
        t = self.transform
        scale = t["scale"]
        raw_step = max(1.0, 40.0 / max(scale, 1e-6))
        step = 10 ** math.floor(math.log10(raw_step))
        if raw_step / step > 5:
            step *= 5
        elif raw_step / step > 2:
            step *= 2

        pen = QPen(QColor(THEME["grid"]), 1)
        painter.setPen(pen)
        x = math.floor(t["min_x"] / step) * step
        while x <= t["max_x"]:
            p1 = self.world_to_screen(x, t["min_y"])
            p2 = self.world_to_screen(x, t["max_y"])
            painter.drawLine(p1, p2)
            x += step
        y = math.floor(t["min_y"] / step) * step
        while y <= t["max_y"]:
            p1 = self.world_to_screen(t["min_x"], y)
            p2 = self.world_to_screen(t["max_x"], y)
            painter.drawLine(p1, p2)
            y += step

    def _draw_axes(self, painter):
        pen = QPen(QColor(THEME["axis"]), 1)
        pen.setStyle(DASH_LINE)
        painter.setPen(pen)
        t = self.transform
        if t["min_x"] <= 0.0 <= t["max_x"]:
            painter.drawLine(self.world_to_screen(0, t["min_y"]), self.world_to_screen(0, t["max_y"]))
        if t["min_y"] <= 0.0 <= t["max_y"]:
            painter.drawLine(self.world_to_screen(t["min_x"], 0), self.world_to_screen(t["max_x"], 0))

    def _draw_mission_paths(self, painter):
        for vehicle_id, steps in sorted(self.episodes.items()):
            entry = self.registry.get(int(vehicle_id), {})
            points = []
            if entry:
                points.append(self.world_to_screen(entry.get("spawn_x", 0.0), entry.get("spawn_y", 0.0)))
            points.extend(self.world_to_screen(step.get("x", 0.0), step.get("y", 0.0)) for step in steps)
            if len(points) < 2:
                continue
            pen = QPen(agent_color(vehicle_id), 2)
            pen.setStyle(DASH_LINE)
            painter.setPen(pen)
            for p1, p2 in zip(points, points[1:]):
                painter.drawLine(p1, p2)

    def _draw_points(self, painter):
        painter.setFont(QFont("Pretendard", max(9, int(9 * app_font_scale()))))
        for kind, ident, x, y, data in self._points():
            point = self.world_to_screen(x, y)
            if kind == "task":
                assigned_vehicle = data.get("assigned_vehicle_id")
                color = agent_color(assigned_vehicle) if assigned_vehicle else QColor(THEME["text"])
                painter.setBrush(qt_attr(Qt, "BrushStyle", "NoBrush"))
                painter.setPen(QPen(color, 2))
                painter.drawRect(QRectF(point.x() - 5, point.y() - 5, 10, 10))
                label = f"T{ident}"
            elif kind == "agent":
                state = str(data.get("state", "active"))
                color = agent_color(ident)
                border = QColor(THEME["text"])
                if state in {"low_battery", "stale"}:
                    border = QColor(THEME["amber"])
                elif state in {"failed", "lost", "disabled"}:
                    border = QColor(THEME["red"])
                ghosted = state in {"stale", "lost"}
                if ghosted:
                    painter.setOpacity(0.45)
                painter.setBrush(color)
                painter.setPen(QPen(border, 2))
                painter.drawEllipse(point, 9, 9)
                painter.setPen(QPen(QColor(THEME["bg"]), 1))
                painter.drawLine(point + QPointF(-5, 0), point + QPointF(5, 0))
                painter.drawLine(point + QPointF(0, -5), point + QPointF(0, 5))
                if ghosted:
                    painter.setOpacity(1.0)
                label = f"A{ident}"
            else:
                if kind == "spawn":
                    vehicle_id = int(ident) + 1
                elif kind == "vehicle":
                    vehicle_id = int(ident)
                else:
                    vehicle_id = int(ident[0])
                color = agent_color(vehicle_id)
                painter.setBrush(color)
                painter.setPen(QPen(QColor(THEME["bg"]), 1))
                radius = 7 if kind == "spawn" else 5
                painter.drawEllipse(point, radius, radius)
                if kind == "spawn":
                    label = f"{ident + 1}:{data.get('vehicle_type', 'unknown')}"
                elif kind == "vehicle":
                    label = f"vehicle{ident}"
                else:
                    label = str(ident[1] + 1)
            painter.setPen(QColor(THEME["map_label"]))
            painter.drawText(point + QPointF(9, -7), label)

    def _find_spawn_index(self, point):
        best = None
        for index, entry in enumerate(self.entries):
            p = self.world_to_screen(entry["spawn_x"], entry["spawn_y"])
            dist = math.hypot(point.x() - p.x(), point.y() - p.y())
            if dist <= 14.0 and (best is None or dist < best[0]):
                best = (dist, index)
        return None if best is None else best[1]

    def _find_task_id(self, point):
        best = None
        for task in self.tasks:
            p = self.world_to_screen(task.get("x", 0.0), task.get("y", 0.0))
            dist = math.hypot(point.x() - p.x(), point.y() - p.y())
            if dist <= 14.0 and (best is None or dist < best[0]):
                best = (dist, int(task.get("task_id", 0)))
        return None if best is None else best[1]

    def _find_waypoint(self, point):
        best = None
        for vehicle_id, steps in self.episodes.items():
            for step_index, step in enumerate(steps):
                if str(step.get("mode", "position")) != "position":
                    continue
                p = self.world_to_screen(step.get("x", 0.0), step.get("y", 0.0))
                dist = math.hypot(point.x() - p.x(), point.y() - p.y())
                if dist <= 14.0 and (best is None or dist < best[0]):
                    best = (dist, int(vehicle_id), int(step_index))
        return None if best is None else (best[1], best[2])

    def wheelEvent(self, event):
        if not self.transform:
            return
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 1.18 if delta > 0 else 1.0 / 1.18
        new_zoom = max(0.25, min(24.0, self.view_zoom * factor))
        factor = new_zoom / self.view_zoom
        if abs(factor - 1.0) < 1e-9:
            return
        pos = event.position() if hasattr(event, "position") else event.posF()
        world_x, world_y = self.screen_to_world(pos)
        t = self.transform
        cx = (t["min_x"] + t["max_x"]) / 2.0
        cy = (t["min_y"] + t["max_y"]) / 2.0
        new_cx = world_x + (cx - world_x) / factor
        new_cy = world_y + (cy - world_y) / factor
        fit_cx, fit_cy = self._fit_center
        self.view_zoom = new_zoom
        self.view_pan = (fit_cx - new_cx, fit_cy - new_cy)
        self.update()

    def mousePressEvent(self, event):
        point = event.position() if hasattr(event, "position") else event.pos()
        if event.button() == MIDDLE_BUTTON:
            self.reset_view()
            return
        if event.button() == RIGHT_BUTTON:
            self._pan_drag = (point.x(), point.y(), self.view_pan[0], self.view_pan[1])
            return
        if event.button() != LEFT_BUTTON:
            return
        if self.task_editing:
            self.drag_task_id = self._find_task_id(point)
        elif self.waypoint_editing:
            self.drag_waypoint = self._find_waypoint(point)
        elif self.entries:
            self.drag_index = self._find_spawn_index(point)

    def mouseMoveEvent(self, event):
        point = event.position() if hasattr(event, "position") else event.pos()
        if self._pan_drag is not None and self.transform:
            scale = self.transform["scale"]
            dx_px = point.x() - self._pan_drag[0]
            dy_px = point.y() - self._pan_drag[1]
            self.view_pan = (
                self._pan_drag[2] + dx_px / scale,
                self._pan_drag[3] - dy_px / scale,
            )
            self.update()
            return
        x, y = self.screen_to_world(point)
        if self.drag_task_id is not None:
            self.taskMoved.emit(int(self.drag_task_id), round(float(x), 3), round(float(y), 3))
            return
        if self.drag_waypoint is not None:
            vehicle_id, step_index = self.drag_waypoint
            self.waypointMoved.emit(int(vehicle_id), int(step_index), round(float(x), 3), round(float(y), 3))
            return
        if self.drag_index is not None and self.entries:
            self.entries[self.drag_index]["spawn_x"] = round(float(x), 3)
            self.entries[self.drag_index]["spawn_y"] = round(float(y), 3)
            self.entriesChanged.emit()
            self.update()

    def mouseReleaseEvent(self, _event):
        self.drag_index = None
        self.drag_task_id = None
        self.drag_waypoint = None
        self._pan_drag = None

    def mouseDoubleClickEvent(self, event):
        point = event.position() if hasattr(event, "position") else event.pos()
        if self.task_editing:
            if self._find_task_id(point) is None:
                x, y = self.screen_to_world(point)
                self.taskAdded.emit(round(float(x), 3), round(float(y), 3))
            return
        if self.waypoint_editing:
            if self._find_waypoint(point) is None:
                x, y = self.screen_to_world(point)
                self.waypointAdded.emit(round(float(x), 3), round(float(y), 3))
            return
        if not self.entries:
            return
        index = self._find_spawn_index(point)
        if index is not None:
            self.editRequested.emit(index)


class OpsMap(MapPreview):
    """COP-style live map: breadcrumb trails, pulsing live markers, assignment lines."""

    zoneCompleted = Signal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.trails = {}
        self.assignments = {}
        self.selected_vehicle = None
        self.zone_editing = False
        self.zone_shape = "polygon"
        self.zone_draft = []
        self.zone_circle_center = None
        self._pulse = 0.0
        self._pulse_timer = QTimer(self)
        self._pulse_timer.timeout.connect(self._tick_pulse)
        self.setMinimumHeight(420)

    def set_selected(self, vehicle_id):
        self.selected_vehicle = None if vehicle_id is None else int(vehicle_id)
        self.update()

    def set_zone_editing(self, enabled):
        self.zone_editing = bool(enabled)
        self.zone_draft = []
        self.zone_circle_center = None
        self._update_zone_tooltip()
        self.update()

    def set_zone_shape(self, shape):
        self.zone_shape = "circle" if str(shape) == "circle" else "polygon"
        self.zone_draft = []
        self.zone_circle_center = None
        self._update_zone_tooltip()
        self.update()

    def _update_zone_tooltip(self):
        if not self.zone_editing:
            self.setToolTip("")
        elif self.zone_shape == "circle":
            self.setToolTip("첫 클릭: 중심, 두 번째 클릭: 반지름 확정, 우클릭: 취소")
        else:
            self.setToolTip("클릭: 꼭짓점 추가, 더블클릭: 존 완성(3점 이상), 우클릭: 취소")

    def mousePressEvent(self, event):
        if self.zone_editing:
            point = event.position() if hasattr(event, "position") else event.pos()
            if event.button() == LEFT_BUTTON:
                x, y = self.screen_to_world(point)
                if self.zone_shape == "circle":
                    if self.zone_circle_center is None:
                        self.zone_circle_center = (round(float(x), 3), round(float(y), 3))
                    else:
                        center_x, center_y = self.zone_circle_center
                        radius = math.hypot(float(x) - center_x, float(y) - center_y)
                        self.zone_circle_center = None
                        if radius >= 0.5:
                            self.zoneCompleted.emit(
                                {
                                    "shape": "circle",
                                    "center": [center_x, center_y],
                                    "radius": round(radius, 2),
                                }
                            )
                    self.update()
                    return
                self.zone_draft.append((round(float(x), 3), round(float(y), 3)))
                self.update()
                return
            if event.button() == RIGHT_BUTTON:
                self.zone_draft = []
                self.zone_circle_center = None
                self.update()
                return
        super().mousePressEvent(event)

    def mouseDoubleClickEvent(self, event):
        if self.zone_editing:
            point = event.position() if hasattr(event, "position") else event.pos()
            if self.zone_shape == "circle":
                return
            # The double-click's own press already appended a vertex; drop it.
            if len(self.zone_draft) >= 2:
                last = self.world_to_screen(*self.zone_draft[-1])
                if math.hypot(point.x() - last.x(), point.y() - last.y()) <= 6.0:
                    self.zone_draft.pop()
            if len(self.zone_draft) >= 3:
                self.zoneCompleted.emit(
                    {"shape": "polygon", "points": [list(p) for p in self.zone_draft]}
                )
            self.zone_draft = []
            self.update()
            return
        super().mouseDoubleClickEvent(event)

    def showEvent(self, event):
        self._pulse_timer.start(80)
        super().showEvent(event)

    def hideEvent(self, event):
        self._pulse_timer.stop()
        super().hideEvent(event)

    def _tick_pulse(self):
        self._pulse = (self._pulse + 0.055) % 1.0
        self.update()

    def set_agent_statuses(self, statuses):
        for vehicle_id, status in (statuses or {}).items():
            wx = status.get("world_x")
            wy = status.get("world_y")
            if wx is None or wy is None:
                continue
            trail = self.trails.setdefault(int(vehicle_id), [])
            if not trail or (abs(trail[-1][0] - float(wx)) + abs(trail[-1][1] - float(wy))) > 0.05:
                trail.append((float(wx), float(wy)))
                if len(trail) > 600:
                    del trail[: len(trail) - 600]
        super().set_agent_statuses(statuses)

    def set_assignments(self, assignments):
        self.assignments = {int(k): [int(t) for t in v] for k, v in (assignments or {}).items()}
        self.update()

    def clear_trails(self):
        self.trails = {}
        self.update()

    def _draw_extra_underlay(self, painter):
        for vehicle_id, trail in self.trails.items():
            if len(trail) < 2:
                continue
            base = agent_color(vehicle_id)
            n = len(trail)
            prev = self.world_to_screen(*trail[0])
            for index in range(1, n):
                point = self.world_to_screen(*trail[index])
                color = QColor(base)
                color.setAlpha(int(25 + 130 * (index / float(n))))
                painter.setPen(QPen(color, 2))
                painter.drawLine(prev, point)
                prev = point

    def _draw_extra_overlay(self, painter):
        if not self.assignments:
            return
        task_by_id = {int(task.get("task_id", 0)): task for task in self.tasks}
        for vehicle_id, task_ids in self.assignments.items():
            target = None
            for task_id in task_ids:
                task = task_by_id.get(int(task_id))
                if task is None:
                    continue
                if str(task.get("status", "pending")) != "done":
                    target = task
                    break
            if target is None:
                continue
            status = self.agent_statuses.get(int(vehicle_id), {})
            sx = status.get("world_x")
            sy = status.get("world_y")
            if sx is None or sy is None:
                entry = self.registry.get(int(vehicle_id), {})
                sx = entry.get("spawn_x")
                sy = entry.get("spawn_y")
            if sx is None or sy is None:
                continue
            color = QColor(agent_color(vehicle_id))
            color.setAlpha(150)
            painter.setPen(QPen(color, 2))
            p1 = self.world_to_screen(float(sx), float(sy))
            p2 = self.world_to_screen(float(target.get("x", 0.0)), float(target.get("y", 0.0)))
            painter.drawLine(p1, p2)
            painter.setBrush(color)
            painter.setPen(NO_PEN)
            painter.drawEllipse(p2, 4, 4)

    def _draw_extra_top(self, painter):
        radius = 10.0 + 16.0 * self._pulse
        alpha = int(150 * (1.0 - self._pulse))
        for vehicle_id, status in self.agent_statuses.items():
            wx = status.get("world_x")
            wy = status.get("world_y")
            if wx is None or wy is None:
                continue
            state = str(status.get("state", "active"))
            if state in {"failed", "lost"}:
                color = QColor(THEME["red"])
            elif state in {"low_battery", "stale"}:
                color = QColor(THEME["amber"])
            else:
                color = QColor(agent_color(vehicle_id))
            color.setAlpha(alpha)
            painter.setBrush(qt_attr(Qt, "BrushStyle", "NoBrush"))
            painter.setPen(QPen(color, 2))
            painter.drawEllipse(self.world_to_screen(float(wx), float(wy)), radius, radius)

        if self.selected_vehicle is not None:
            status = self.agent_statuses.get(self.selected_vehicle, {})
            wx = status.get("world_x")
            wy = status.get("world_y")
            if wx is None or wy is None:
                entry = self.registry.get(self.selected_vehicle, {})
                wx = entry.get("spawn_x")
                wy = entry.get("spawn_y")
            if wx is not None and wy is not None:
                painter.setBrush(qt_attr(Qt, "BrushStyle", "NoBrush"))
                painter.setPen(QPen(QColor("#FFFFFF"), 2))
                painter.drawEllipse(self.world_to_screen(float(wx), float(wy)), 14.0, 14.0)

        if self.zone_editing and self.zone_draft:
            accent = QColor(THEME["blue_soft"])
            pen = QPen(accent, 2)
            pen.setStyle(DASH_LINE)
            painter.setPen(pen)
            screen_points = [self.world_to_screen(x, y) for x, y in self.zone_draft]
            for p1, p2 in zip(screen_points, screen_points[1:]):
                painter.drawLine(p1, p2)
            painter.setBrush(accent)
            painter.setPen(NO_PEN)
            for point in screen_points:
                painter.drawEllipse(point, 4, 4)

        if self.zone_editing and self.zone_circle_center is not None:
            accent = QColor(THEME["blue_soft"])
            center = self.world_to_screen(*self.zone_circle_center)
            painter.setBrush(accent)
            painter.setPen(NO_PEN)
            painter.drawEllipse(center, 4, 4)
            painter.setPen(QPen(accent, 1))
            painter.drawText(center + QPointF(10, -8), "두 번째 클릭으로 반지름 확정")


class BatteryBar(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.value = None
        self.setFixedHeight(8)
        self.setMinimumWidth(70)

    def set_value(self, value):
        self.value = None if value is None else max(0.0, min(1.0, float(value)))
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(ANTIALIASING, True)
        painter.setPen(NO_PEN)
        painter.setBrush(QColor(THEME["input"]))
        painter.drawRoundedRect(QRectF(self.rect()), 4, 4)
        if self.value is None:
            return
        fill = QRectF(self.rect())
        fill.setWidth(max(6.0, fill.width() * self.value))
        painter.setBrush(QColor(battery_color(self.value)))
        painter.drawRoundedRect(fill, 4, 4)


class FleetRow(QWidget):
    def __init__(self, vehicle_id, on_click=None, parent=None):
        super().__init__(parent)
        self.vehicle_id = int(vehicle_id)
        self.on_click = on_click
        self.setObjectName("fleetRow")
        self.setAttribute(WA_STYLED_BACKGROUND, True)
        layout = QGridLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setHorizontalSpacing(8)
        layout.setVerticalSpacing(3)
        self.dot = QLabel("●")
        self.dot.setStyleSheet(f"color: {agent_color(vehicle_id).name()}; font-weight: 700;")
        self.name = QLabel(f"vehicle{vehicle_id}")
        self.name.setStyleSheet("font-weight: 600;")
        self.state = QLabel("-")
        self.battery = BatteryBar()
        self.battery_text = QLabel("-")
        self.battery_text.setStyleSheet(f"color: {THEME['text2']};")
        self.position = QLabel("-")
        self.position.setStyleSheet(f"color: {THEME['text2']};")
        self.position.setFont(mono_font())
        layout.addWidget(self.dot, 0, 0)
        layout.addWidget(self.name, 0, 1)
        layout.addWidget(self.state, 0, 2, ALIGN_RIGHT | ALIGN_VCENTER)
        layout.addWidget(self.battery, 1, 0, 1, 2)
        layout.addWidget(self.battery_text, 1, 2, ALIGN_RIGHT | ALIGN_VCENTER)
        layout.addWidget(self.position, 2, 0, 1, 3)
        layout.setColumnStretch(1, 1)
        self.set_selected(False)

    def set_selected(self, selected):
        border = THEME["blue"] if selected else "transparent"
        self.setStyleSheet(
            f"QWidget#fleetRow {{ background: {THEME['card']}; border-radius: 10px;"
            f" border: 1px solid {border}; }}"
        )

    def mousePressEvent(self, event):
        if self.on_click is not None and event.button() == LEFT_BUTTON:
            self.on_click(self.vehicle_id)
        super().mousePressEvent(event)

    def update_status(self, entry, status):
        vehicle_type = entry.get("vehicle_type", "unknown")
        self.name.setText(f"vehicle{self.vehicle_id} · {vehicle_type}")
        state = str(status.get("state", "active"))
        self.state.setText(vehicle_state_label(state))
        self.state.setStyleSheet(f"color: {vehicle_state_color(state)}; font-weight: 700;")
        remaining = status.get("battery_remaining")
        self.battery.set_value(remaining)
        self.battery_text.setText("-" if remaining is None else f"{float(remaining) * 100.0:.0f}%")
        wx = status.get("world_x")
        wy = status.get("world_y")
        wz = status.get("world_z")
        if wx is None or wy is None:
            self.position.setText(tr("위치 수신 대기"))
        else:
            z_text = "" if wz is None else f"  Z {float(wz):.1f}"
            self.position.setText(f"X {float(wx):.1f}  Y {float(wy):.1f}{z_text}")


class ResidualSparkline(QWidget):
    """Log-scale primal/dual residual convergence plot for MURDTAP."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.history = []
        self.setFixedHeight(72)
        self.setVisible(False)

    def set_history(self, history):
        cleaned = []
        for pair in history or []:
            try:
                rp, rd = float(pair[0]), float(pair[1])
            except Exception:
                continue
            cleaned.append((max(rp, 1e-12), max(rd, 1e-12)))
        self.history = cleaned
        self.setVisible(len(cleaned) >= 2)
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(ANTIALIASING, True)
        painter.setPen(NO_PEN)
        painter.setBrush(QColor(THEME["card"]))
        painter.drawRoundedRect(QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5), 10, 10)
        if len(self.history) < 2:
            return
        logs = [(math.log10(rp), math.log10(rd)) for rp, rd in self.history]
        values = [v for pair in logs for v in pair]
        low, high = min(values), max(values)
        if high - low < 1e-9:
            high = low + 1.0
        margin = 10.0
        w = self.width() - 2 * margin
        h = self.height() - 2 * margin

        def to_point(index, value):
            x = margin + w * (index / float(len(logs) - 1))
            y = margin + h * (1.0 - (value - low) / (high - low))
            return QPointF(x, y)

        for series_index, color_key in ((0, "blue_soft"), (1, "amber")):
            pen = QPen(QColor(THEME[color_key]), 2)
            painter.setPen(pen)
            prev = to_point(0, logs[0][series_index])
            for index in range(1, len(logs)):
                point = to_point(index, logs[index][series_index])
                painter.drawLine(prev, point)
                prev = point
            painter.setBrush(QColor(THEME[color_key]))
            painter.setPen(NO_PEN)
            painter.drawEllipse(prev, 3, 3)
        painter.setPen(QColor(THEME["text3"]))
        painter.setFont(QFont("Pretendard", max(8, int(7 * app_font_scale()))))
        painter.drawText(
            QPointF(margin + 2, self.height() - 7),
            f"MURDTAP 수렴 — primal/dual residual (log), {len(self.history)}회 반복",
        )


class MissionTimeline(QWidget):
    """Gantt strip of the allocated schedule per vehicle with a live now-cursor."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.rows = []
        self.total_s = 0.0
        self.t0 = None
        self.setFixedHeight(96)
        self.setVisible(False)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.update)

    def showEvent(self, event):
        self._timer.start(1000)
        super().showEvent(event)

    def hideEvent(self, event):
        self._timer.stop()
        super().hideEvent(event)

    def set_schedule(self, registry, assignments, tasks):
        task_by_id = {int(task.get("task_id", 0)): task for task in (tasks or [])}
        rows = []
        total = 0.0
        for vehicle_id in sorted(assignments or {}):
            task_ids = assignments[vehicle_id]
            if not task_ids:
                continue
            entry = registry.get(int(vehicle_id), {})
            speed = VEHICLE_SPEED_MPS.get(str(entry.get("vehicle_type", "")), 4.0)
            x = float(entry.get("spawn_x", 0.0))
            y = float(entry.get("spawn_y", 0.0))
            t = 0.0
            segments = []
            for task_id in task_ids:
                task = task_by_id.get(int(task_id))
                if task is None:
                    continue
                tx, ty = float(task.get("x", 0.0)), float(task.get("y", 0.0))
                travel = math.hypot(tx - x, ty - y) / max(speed, 0.1)
                hold = max(0.0, float(task.get("hold_s", 0.0)))
                segments.append((t, travel, None))
                t += travel
                segments.append((t, hold, int(task_id)))
                t += hold
                x, y = tx, ty
            if segments:
                rows.append((int(vehicle_id), segments, t))
                total = max(total, t)
        self.rows = rows
        self.total_s = max(total, 1.0)
        self.t0 = time.time() if rows else None
        row_h = 22 * max(1, app_font_scale() / 2.0)
        self.setFixedHeight(int(34 + row_h * min(len(rows), 6)) if rows else 96)
        self.setVisible(bool(rows))
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(ANTIALIASING, True)
        painter.setPen(NO_PEN)
        painter.setBrush(QColor(THEME["card"]))
        painter.drawRoundedRect(QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5), 10, 10)
        if not self.rows:
            return
        margin = 10.0
        label_w = max(46.0, 26.0 * app_font_scale())
        plot_x = margin + label_w
        plot_w = max(10.0, self.width() - plot_x - margin)
        row_h = (self.height() - 26 - margin) / max(1, min(len(self.rows), 6))
        painter.setFont(QFont("Pretendard", max(8, int(7 * app_font_scale()))))

        def to_x(seconds):
            return plot_x + plot_w * (seconds / self.total_s)

        for index, (vehicle_id, segments, _end) in enumerate(self.rows[:6]):
            top = margin + index * row_h
            color = agent_color(vehicle_id)
            painter.setPen(QColor(THEME["text2"]))
            painter.drawText(QPointF(margin, top + row_h * 0.62), f"V{vehicle_id}")
            for start, duration, task_id in segments:
                if duration <= 0.0:
                    continue
                rect = QRectF(to_x(start), top + row_h * 0.18, max(2.0, plot_w * duration / self.total_s), row_h * 0.6)
                fill = QColor(color)
                fill.setAlpha(70 if task_id is None else 210)
                painter.setPen(NO_PEN)
                painter.setBrush(fill)
                painter.drawRoundedRect(rect, 3, 3)
                if task_id is not None and rect.width() > 26:
                    painter.setPen(QColor(THEME["on_accent"]))
                    painter.drawText(rect.adjusted(4, 0, 0, 0), ALIGN_LEFT | ALIGN_VCENTER, f"T{task_id}")

        axis_y = self.height() - 14.0
        painter.setPen(QColor(THEME["text3"]))
        step = max(10.0, round(self.total_s / 5.0 / 10.0) * 10.0)
        tick = 0.0
        while tick <= self.total_s + 1e-6:
            painter.drawText(QPointF(to_x(tick) - 6, axis_y + 10), f"{int(tick)}s")
            tick += step

        if self.t0 is not None:
            elapsed = time.time() - self.t0
            if 0.0 <= elapsed <= self.total_s:
                now_x = to_x(elapsed)
                painter.setPen(QPen(QColor(THEME["red"]), 2))
                painter.drawLine(QPointF(now_x, margin - 3), QPointF(now_x, axis_y))


class MissionRecorder:
    """Append-only JSONL recorder for a run: telemetry, events, decisions."""

    def __init__(self, directory="/tmp/realgazebo_runs"):
        self.directory = directory
        self.path = None
        self._file = None

    @property
    def active(self):
        return self._file is not None

    def start(self):
        os.makedirs(self.directory, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(self.directory, f"run_{stamp}.jsonl")
        self._file = open(self.path, "a", encoding="utf-8")
        self.record("meta", {"version": 1, "started_at": stamp})
        return self.path

    def stop(self):
        if self._file is not None:
            self._file.close()
        self._file = None

    def record(self, record_type, payload):
        if self._file is None:
            return
        try:
            entry = {"t": round(time.time(), 3), "type": str(record_type)}
            entry.update(payload)
            self._file.write(json.dumps(entry, ensure_ascii=False) + "\n")
            self._file.flush()
        except Exception:
            pass


RULE_EFFECT_LABELS = {
    "notify": "알림만",
    "mark_failed": "실패 표시",
    "reallocate": "실패 표시 후 재할당",
}
RULE_EFFECT_CODES = {label: code for code, label in RULE_EFFECT_LABELS.items()}
DEFAULT_RULES = {
    "low_battery": {"name": "저배터리", "enabled": True, "threshold": 25.0, "unit": "%", "effect": "notify"},
    "link_lost": {"name": "신호 손실", "enabled": True, "threshold": None, "unit": "", "effect": "notify"},
    "zone_breach": {"name": "금지구역 침범", "enabled": True, "threshold": None, "unit": "", "effect": "notify"},
    "zone_approach": {"name": "금지구역 접근", "enabled": True, "threshold": 5.0, "unit": "m", "effect": "notify"},
}


class RulesDialog(QDialog):
    """Condition -> effect automation rules (Automate/Lattice pattern)."""

    def __init__(self, rules, parent=None):
        super().__init__(parent)
        self.setWindowTitle("자동화 룰 설정")
        layout = QVBoxLayout(self)
        intro = QLabel("조건이 발동하면 선택한 효과가 실행됩니다. '재할당'은 대응안(COA) 선택 창을 띄웁니다.")
        intro.setObjectName("mutedLabel")
        intro.setWordWrap(True)
        layout.addWidget(intro)

        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        self.controls = {}
        for row, (rule_id, rule) in enumerate(rules.items()):
            enabled = QCheckBox(rule["name"])
            enabled.setChecked(bool(rule.get("enabled")))
            grid.addWidget(enabled, row, 0)
            threshold = None
            if rule.get("threshold") is not None:
                unit = str(rule.get("unit", "%") or "%")
                maximum = 200.0 if unit == "m" else 99.0
                threshold = make_double_spin(float(rule["threshold"]), minimum=1.0, maximum=maximum, step=1.0, decimals=0)
                threshold.setSuffix(f" {unit}")
                grid.addWidget(QLabel("임계값"), row, 1)
                grid.addWidget(threshold, row, 2)
            effect = make_combo(list(RULE_EFFECT_LABELS.values()), RULE_EFFECT_LABELS.get(rule.get("effect", "notify")))
            grid.addWidget(effect, row, 3)
            self.controls[rule_id] = (enabled, threshold, effect)
        layout.addLayout(grid)

        buttons = QDialogButtonBox(DIALOG_OK | DIALOG_CANCEL)
        ok_button = buttons.button(DIALOG_OK)
        cancel_button = buttons.button(DIALOG_CANCEL)
        if ok_button:
            ok_button.setText("저장")
            ok_button.setProperty("variant", "primary")
        if cancel_button:
            cancel_button.setText("취소")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        translate_widget_tree(self)

    def apply_to(self, rules):
        for rule_id, (enabled, threshold, effect) in self.controls.items():
            rules[rule_id]["enabled"] = enabled.isChecked()
            if threshold is not None:
                rules[rule_id]["threshold"] = float(threshold.value())
            rules[rule_id]["effect"] = RULE_EFFECT_CODES.get(effect.currentText(), "notify")
        return rules


class ZoneManagerDialog(QDialog):
    """List, rename, retype, altitude-band, enable/disable and delete zones."""

    COLUMNS = ["ID", "이름", "종류", "모양", "고도", "사용"]

    def __init__(self, zones, parent=None):
        super().__init__(parent)
        self.setWindowTitle("존 관리")
        self.zones = [dict(zone) for zone in zones]
        layout = QVBoxLayout(self)

        self.table = QTableWidget(0, len(self.COLUMNS))
        self.table.setHorizontalHeaderLabels(self.COLUMNS)
        configure_table(self.table)
        self.table.setSelectionMode(SINGLE_SELECTION)
        self.table.itemSelectionChanged.connect(self._load_selected)
        layout.addWidget(self.table, 1)

        form = QGridLayout()
        self.name_edit = QLineEdit()
        self.kind_combo = make_combo(list(ZONE_KIND_LABELS.values()), ZONE_KIND_LABELS["keep_out"])
        self.enabled_cb = QCheckBox("사용")
        self.alt_cb = QCheckBox("고도 제한")
        self.min_alt = make_double_spin(0.0, minimum=0.0, maximum=1000.0, step=5.0, decimals=0)
        self.max_alt = make_double_spin(50.0, minimum=0.0, maximum=1000.0, step=5.0, decimals=0)
        form.addWidget(QLabel("이름"), 0, 0)
        form.addWidget(self.name_edit, 0, 1)
        form.addWidget(QLabel("종류"), 0, 2)
        form.addWidget(self.kind_combo, 0, 3)
        form.addWidget(self.enabled_cb, 0, 4)
        form.addWidget(self.alt_cb, 1, 0)
        form.addWidget(QLabel("최소(m)"), 1, 1)
        form.addWidget(self.min_alt, 1, 2)
        form.addWidget(QLabel("최대(m)"), 1, 3)
        form.addWidget(self.max_alt, 1, 4)
        layout.addLayout(form)

        buttons_row = QHBoxLayout()
        apply_btn = QPushButton("선택 적용")
        apply_btn.setProperty("variant", "tonal")
        apply_btn.clicked.connect(self._apply_to_selected)
        delete_btn = QPushButton("선택 삭제")
        delete_btn.setProperty("variant", "danger")
        delete_btn.clicked.connect(self._delete_selected)
        buttons_row.addWidget(apply_btn)
        buttons_row.addWidget(delete_btn)
        buttons_row.addStretch(1)
        layout.addLayout(buttons_row)

        buttons = QDialogButtonBox(DIALOG_OK | DIALOG_CANCEL)
        ok_button = buttons.button(DIALOG_OK)
        cancel_button = buttons.button(DIALOG_CANCEL)
        if ok_button:
            ok_button.setText("저장")
            ok_button.setProperty("variant", "primary")
        if cancel_button:
            cancel_button.setText("취소")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.resize(760, 480)
        self._refresh_table()
        translate_widget_tree(self)

    def _refresh_table(self):
        self.table.setRowCount(len(self.zones))
        for row, zone in enumerate(self.zones):
            lo, hi = zone.get("min_alt"), zone.get("max_alt")
            if lo is None and hi is None:
                alt_text = "-"
            else:
                alt_text = f"{0 if lo is None else lo:g}~{'∞' if hi is None else f'{hi:g}'}m"
            values = [
                f"Z{zone.get('zone_id')}",
                zone.get("name") or "-",
                ZONE_KIND_LABELS.get(str(zone.get("kind")), "?"),
                ZONE_SHAPE_LABELS.get(str(zone.get("shape")), "?"),
                alt_text,
                tr("예") if zone.get("enabled", True) else tr("아니오"),
            ]
            for col, value in enumerate(values):
                item = QTableWidgetItem(str(value))
                if col == 5 and not zone.get("enabled", True):
                    item.setForeground(QColor(THEME["text3"]))
                self.table.setItem(row, col, item)

    def _selected_row(self):
        rows = sorted({index.row() for index in self.table.selectedIndexes()})
        return rows[0] if rows else None

    def _load_selected(self):
        row = self._selected_row()
        if row is None or row >= len(self.zones):
            return
        zone = self.zones[row]
        self.name_edit.setText(str(zone.get("name") or ""))
        self.kind_combo.setCurrentText(ZONE_KIND_LABELS.get(str(zone.get("kind")), ZONE_KIND_LABELS["keep_out"]))
        self.enabled_cb.setChecked(bool(zone.get("enabled", True)))
        has_alt = zone.get("min_alt") is not None or zone.get("max_alt") is not None
        self.alt_cb.setChecked(has_alt)
        self.min_alt.setValue(float(zone.get("min_alt") or 0.0))
        self.max_alt.setValue(float(zone.get("max_alt") or 50.0))

    def _apply_to_selected(self):
        row = self._selected_row()
        if row is None or row >= len(self.zones):
            return
        zone = self.zones[row]
        zone["name"] = self.name_edit.text().strip()
        zone["kind"] = (
            "keep_in"
            if self.kind_combo.currentText() == ZONE_KIND_LABELS["keep_in"]
            else "keep_out"
        )
        zone["enabled"] = self.enabled_cb.isChecked()
        if self.alt_cb.isChecked():
            zone["min_alt"] = float(self.min_alt.value())
            max_value = float(self.max_alt.value())
            zone["max_alt"] = max_value if max_value > zone["min_alt"] else None
        else:
            zone["min_alt"] = None
            zone["max_alt"] = None
        self._refresh_table()
        self.table.selectRow(row)

    def _delete_selected(self):
        row = self._selected_row()
        if row is None or row >= len(self.zones):
            return
        del self.zones[row]
        self._refresh_table()

    def result_zones(self):
        return [dict(zone) for zone in self.zones]


class BasemapDialog(QDialog):
    """Anchor the world origin to a lat/lon and pick a free basemap source."""

    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.setWindowTitle("실제 지도 설정")
        self.cleared = False
        settings = dict(settings or {})
        layout = QVBoxLayout(self)
        hint = QLabel(
            "월드 원점(0,0)이 아래 위도/경도에 고정됩니다. 위성(Esri)·도로(OSM)는 무료 타일이며 "
            "다운로드 후 캐시됩니다. 오프라인 이미지는 북쪽이 위인 지도 캡처와 실제 가로폭(m)이 필요합니다."
        )
        hint.setWordWrap(True)
        hint.setObjectName("mutedLabel")
        layout.addWidget(hint)

        grid = QGridLayout()
        self.source = make_combo(
            list(BASEMAP_LABELS.values()),
            BASEMAP_LABELS.get(str(settings.get("source", "esri")), BASEMAP_LABELS["esri"]),
        )
        # 기본 위치: 광주과학기술원(GIST)
        self.lat = QLineEdit(f"{float(settings.get('lat', 35.228100)):.6f}")
        self.lon = QLineEdit(f"{float(settings.get('lon', 126.843000)):.6f}")
        self.radius = make_double_spin(float(settings.get("radius_m", 1500.0)), minimum=200.0, maximum=20000.0, step=100.0, decimals=0)
        self.opacity = make_double_spin(float(settings.get("opacity", 0.65)) * 100.0, minimum=10.0, maximum=100.0, step=5.0, decimals=0)
        self.opacity.setSuffix(" %")
        self.offline_path = QLineEdit(str(settings.get("offline_path", "")))
        browse = QPushButton("찾기")
        browse.clicked.connect(self._browse)
        self.offline_width = make_double_spin(float(settings.get("offline_width_m", 2000.0)), minimum=100.0, maximum=50000.0, step=100.0, decimals=0)
        rows = [
            ("소스", self.source, None),
            ("위도", self.lat, None),
            ("경도", self.lon, None),
            ("반경(m)", self.radius, None),
            ("밝기(%)", self.opacity, None),
            ("오프라인 이미지", self.offline_path, browse),
            ("가로폭(m)", self.offline_width, None),
        ]
        for row, (label, widget, extra) in enumerate(rows):
            grid.addWidget(QLabel(label), row, 0)
            grid.addWidget(widget, row, 1)
            if extra is not None:
                grid.addWidget(extra, row, 2)
        layout.addLayout(grid)

        buttons_row = QHBoxLayout()
        load_btn = QPushButton("불러오기")
        load_btn.setProperty("variant", "primary")
        load_btn.clicked.connect(self.accept)
        clear_btn = QPushButton("지도 제거")
        clear_btn.setProperty("variant", "danger")
        clear_btn.clicked.connect(self._clear)
        cancel_btn = QPushButton("취소")
        cancel_btn.clicked.connect(self.reject)
        buttons_row.addWidget(load_btn)
        buttons_row.addWidget(clear_btn)
        buttons_row.addStretch(1)
        buttons_row.addWidget(cancel_btn)
        layout.addLayout(buttons_row)
        translate_widget_tree(self)

    def _browse(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "지도 이미지 열기", os.path.expanduser("~"), "이미지 (*.png *.jpg *.jpeg);;모든 파일 (*)"
        )
        if path:
            self.offline_path.setText(path)

    def _clear(self):
        self.cleared = True
        self.accept()

    def result_settings(self):
        source = "esri"
        for code, label in BASEMAP_LABELS.items():
            if label == self.source.currentText():
                source = code
                break
        return {
            "source": source,
            "lat": float(self.lat.text()),
            "lon": float(self.lon.text()),
            "radius_m": float(self.radius.value()),
            "opacity": float(self.opacity.value()) / 100.0,
            "offline_path": self.offline_path.text().strip(),
            "offline_width_m": float(self.offline_width.value()),
        }


class OpsTab(QWidget):
    zonesChanged = Signal(list)
    vehicleFailRequested = Signal(int)
    reallocateRequested = Signal()
    basemapChanged = Signal(object)

    def __init__(self, shared, parent=None):
        super().__init__(parent)
        self.shared = shared
        self.registry = {}
        self.episodes = {}
        self.tasks = []
        self.statuses = {}
        self.manual_states = {}
        self.prev_states = {}
        self.fleet_rows = {}
        self.selected_vehicle = None
        self.zones = []
        self._next_zone_id = 1
        self._breached = set()
        self._outside_keep_in = set()
        self._alert_placeholder = True
        self.recorder = MissionRecorder()
        self.rules = {rule_id: dict(rule) for rule_id, rule in DEFAULT_RULES.items()}
        self._rule_fired = set()
        self._last_auto_realloc = 0.0
        self.basemap_settings = None
        self._basemap_queue = queue.Queue()
        self._basemap_timer = QTimer(self)
        self._basemap_timer.timeout.connect(self._drain_basemap)
        self._build_ui()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 16)
        layout.setSpacing(8)
        layout.addWidget(create_page_header(self, "운영", "ops"))
        splitter = QSplitter()
        layout.addWidget(splitter, 1)

        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(8)
        self.summary = QLabel("")
        self.summary.setTextFormat(qt_attr(Qt, "TextFormat", "RichText"))
        self.summary.setStyleSheet(
            f"background: {THEME['card']}; border-radius: 12px; padding: 12px 14px;"
        )
        left_layout.addWidget(self.summary)

        record_row = QHBoxLayout()
        self.record_btn = QPushButton("기록 시작")
        self.record_btn.setProperty("variant", "tonal")
        self.record_btn.clicked.connect(self._toggle_recording)
        rules_btn = QPushButton("룰 설정")
        rules_btn.clicked.connect(self._edit_rules)
        basemap_btn = QPushButton("실제 지도")
        basemap_btn.setProperty("variant", "tonal")
        basemap_btn.setToolTip("위도/경도를 지정해 위성·도로 지도를 시뮬레이션 바닥에 깝니다 (무료 타일).")
        basemap_btn.clicked.connect(self.open_basemap_dialog)
        self.record_label = QLabel("기록 안 함")
        self.record_label.setObjectName("mutedLabel")
        record_row.addWidget(self.record_btn)
        record_row.addWidget(rules_btn)
        record_row.addWidget(basemap_btn)
        record_row.addWidget(self.record_label, 1)
        left_layout.addLayout(record_row)

        fleet_title = QLabel("함대 상태")
        fleet_title.setObjectName("panelTitle")
        left_layout.addWidget(fleet_title)
        self.fleet_scroll = QScrollArea()
        self.fleet_scroll.setWidgetResizable(True)
        self.fleet_scroll.setFrameShape(qt_attr(QFrame, "Shape", "NoFrame"))
        fleet_host = QWidget()
        self.fleet_layout = QVBoxLayout(fleet_host)
        self.fleet_layout.setContentsMargins(0, 0, 0, 0)
        self.fleet_layout.setSpacing(6)
        self.fleet_layout.addStretch(1)
        self.fleet_scroll.setWidget(fleet_host)
        left_layout.addWidget(self.fleet_scroll, 2)

        alert_title = QLabel("알림 피드")
        alert_title.setObjectName("panelTitle")
        left_layout.addWidget(alert_title)
        self.alerts = QListWidget()
        self.alerts.setFont(mono_font())
        left_layout.addWidget(self.alerts, 1)
        splitter.addWidget(left)

        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(6)
        zone_tools = QHBoxLayout()
        self.zone_edit = QCheckBox("존 편집")
        self.zone_edit.setToolTip("다각형: 클릭으로 꼭짓점, 더블클릭으로 완성 · 원형: 중심 클릭 후 반지름 클릭")
        self.zone_kind = make_combo(list(ZONE_KIND_LABELS.values()), ZONE_KIND_LABELS["keep_out"])
        self.zone_shape_combo = make_combo(list(ZONE_SHAPE_LABELS.values()), ZONE_SHAPE_LABELS["polygon"])
        self.zone_shape_combo.currentTextChanged.connect(
            lambda label: self.map.set_zone_shape(
                "circle" if label == ZONE_SHAPE_LABELS["circle"] else "polygon"
            )
        )
        manage_zone = QPushButton("존 관리")
        manage_zone.clicked.connect(self.manage_zones)
        undo_zone = QPushButton("마지막 존 삭제")
        undo_zone.clicked.connect(self.remove_last_zone)
        zone_tools.addWidget(self.zone_edit)
        zone_tools.addWidget(self.zone_kind)
        zone_tools.addWidget(self.zone_shape_combo)
        zone_tools.addWidget(manage_zone)
        zone_tools.addWidget(undo_zone)
        zone_hint = QLabel("휠: 줌 · 우클릭 드래그: 이동 · 휠클릭: 화면 맞춤")
        zone_hint.setObjectName("mutedLabel")
        zone_tools.addStretch(1)
        zone_tools.addWidget(zone_hint)
        right_layout.addLayout(zone_tools)
        self.map = OpsMap()
        self.zone_edit.toggled.connect(self.map.set_zone_editing)
        self.map.zoneCompleted.connect(self._zone_completed)
        right_layout.addWidget(self.map, 1)
        self.timeline = MissionTimeline()
        right_layout.addWidget(self.timeline)
        legend = QLabel(
            "궤적: 이동 경로  ·  점선: 계획 경로  ·  실선: 현재 할당  ·  깜빡임: 라이브 위치"
        )
        legend.setObjectName("mutedLabel")
        right_layout.addWidget(legend)
        splitter.addWidget(right)
        splitter.setSizes([430, 980])
        placeholder = QListWidgetItem("이벤트 대기 중 — 시뮬레이션을 시작하면 알림이 표시됩니다")
        placeholder.setForeground(QColor(THEME["text3"]))
        self.alerts.addItem(placeholder)
        self._refresh_summary()

    def set_registry(self, registry):
        new_registry = {int(k): dict(v) for k, v in (registry or {}).items()}
        if set(new_registry) != set(self.registry):
            self.map.clear_trails()
            self.prev_states = {}
        self.registry = new_registry
        self._refresh_map()
        self._refresh_fleet()

    def set_mission(self, episodes, registry):
        self.episodes = {int(k): list(v) for k, v in (episodes or {}).items()}
        if registry:
            self.registry.update({int(k): dict(v) for k, v in registry.items()})
        self._refresh_map()

    def refresh_theme(self):
        """Re-apply THEME-derived inline styles after a theme switch."""
        self.summary.setStyleSheet(
            f"background: {THEME['card']}; border-radius: 12px; padding: 12px 14px;"
        )
        for row in list(self.fleet_rows.values()):
            row.setParent(None)
            row.deleteLater()
        self.fleet_rows = {}
        self._push_statuses()
        selected = self.fleet_rows.get(self.selected_vehicle)
        if selected is not None:
            selected.set_selected(True)
        self.map.update()
        self.timeline.update()

    def _toggle_recording(self):
        if self.recorder.active:
            self.recorder.stop()
            self.record_btn.setText(tr("기록 시작"))
            self.record_btn.setProperty("variant", "tonal")
            self.record_label.setText(f"{tr('저장됨')}: {self.recorder.path}")
            self.add_event(f"기록 종료: {self.recorder.path}", "info")
        else:
            try:
                path = self.recorder.start()
            except Exception as exc:
                self.record_label.setText(f"기록 실패: {exc}")
                return
            self.recorder.record("registry", {"registry": {str(k): v for k, v in self.registry.items()}})
            self.recorder.record("zones", {"zones": self.zones})
            self.record_btn.setText(tr("기록 중지"))
            self.record_btn.setProperty("variant", "danger")
            self.record_label.setText(f"{tr('기록 중')}: {os.path.basename(path)}")
            self.add_event("기록 시작", "ok")
        self.record_btn.style().unpolish(self.record_btn)
        self.record_btn.style().polish(self.record_btn)

    def set_allocation(self, assignments, tasks):
        self.tasks = list(tasks or [])
        self.map.set_assignments(assignments)
        self.timeline.set_schedule(self.registry, assignments, self.tasks)
        self._refresh_map()
        self.recorder.record(
            "allocation",
            {"assignments": {str(k): v for k, v in (assignments or {}).items()}, "tasks": self.tasks},
        )

    def set_statuses(self, statuses):
        self.statuses = {int(k): dict(v) for k, v in (statuses or {}).items()}
        self._push_statuses()
        self._process_alerts()
        self._check_zone_breaches()
        self._evaluate_rules()
        if self.recorder.active:
            self.recorder.record(
                "status", {"vehicles": {str(k): v for k, v in self._effective_statuses().items()}}
            )

    def open_basemap_dialog(self):
        dialog = BasemapDialog(self.basemap_settings, self)
        if exec_dialog(dialog) != ACCEPTED:
            return
        if dialog.cleared:
            self.basemap_settings = None
            self.basemapChanged.emit(None)
            self.add_event("실제 지도 제거", "info")
            return
        try:
            settings = dialog.result_settings()
        except Exception as exc:
            show_error(self, "실제 지도", f"위도/경도 값을 확인하세요: {exc}")
            return
        self.load_basemap_settings(settings)

    def load_basemap_settings(self, settings):
        settings = dict(settings or {})
        if str(settings.get("source")) == "offline":
            path = str(settings.get("offline_path", ""))
            image = QImage(path)
            if image.isNull():
                self.add_event(f"지도 이미지를 열 수 없습니다: {path or '(파일 없음)'}", "warn")
                return
            width = max(50.0, float(settings.get("offline_width_m", 2000.0)))
            height = width * image.height() / max(1, image.width())
            payload = {
                "image": image,
                "bounds": (-width / 2.0, -height / 2.0, width / 2.0, height / 2.0),
                "opacity": float(settings.get("opacity", 0.65)),
                "attribution": os.path.basename(path),
            }
            self.basemap_settings = settings
            self.basemapChanged.emit(payload)
            self.recorder.record("basemap", {"settings": settings})
            self.add_event(f"실제 지도 적용 — {BASEMAP_LABELS['offline']}", "ok")
            return
        self.add_event("실제 지도 타일을 불러오는 중…", "info")
        worker = threading.Thread(target=self._basemap_worker, args=(settings,), daemon=True)
        worker.start()
        self._basemap_timer.start(200)

    def _basemap_worker(self, settings):
        try:
            image, bounds, attribution = fetch_basemap(settings)
            self._basemap_queue.put(("ok", settings, image, bounds, attribution))
        except Exception as exc:
            self._basemap_queue.put(("err", settings, None, None, str(exc)))

    def _drain_basemap(self):
        try:
            status, settings, image, bounds, info = self._basemap_queue.get_nowait()
        except queue.Empty:
            return
        self._basemap_timer.stop()
        if status != "ok":
            self.add_event(f"지도 로드 실패: {info}", "warn")
            return
        payload = {
            "image": image,
            "bounds": bounds,
            "opacity": float(settings.get("opacity", 0.65)),
            "attribution": info,
        }
        self.basemap_settings = settings
        self.basemapChanged.emit(payload)
        self.recorder.record("basemap", {"settings": settings})
        source_label = BASEMAP_LABELS.get(str(settings.get("source")), "?")
        self.add_event(
            f"실제 지도 적용 — {source_label} ({settings.get('lat'):.5f}, {settings.get('lon'):.5f})",
            "ok",
        )

    def _edit_rules(self):
        dialog = RulesDialog(self.rules, self)
        if exec_dialog(dialog) == ACCEPTED:
            dialog.apply_to(self.rules)
            summary = ", ".join(
                f"{rule['name']}={RULE_EFFECT_LABELS[rule['effect']]}"
                for rule in self.rules.values()
                if rule["enabled"]
            )
            self.add_event(f"룰 갱신: {summary or '전부 비활성'}", "info")

    def _rule_condition(self, rule_id, rule, vehicle_id, status):
        if rule_id == "low_battery":
            remaining = status.get("battery_remaining")
            return remaining is not None and float(remaining) * 100.0 < float(rule.get("threshold", 25.0))
        if rule_id == "link_lost":
            return str(status.get("state", "")) == "lost"
        if rule_id == "zone_breach":
            return any(vid == vehicle_id for vid, _zone in self._breached)
        if rule_id == "zone_approach":
            wx = status.get("world_x")
            wy = status.get("world_y")
            if wx is None or wy is None:
                return False
            wz = status.get("world_z")
            threshold = float(rule.get("threshold", 5.0))
            for zone in self.zones:
                if not zone.get("enabled", True) or str(zone.get("kind")) != "keep_out":
                    continue
                if not zone_altitude_overlaps(zone, wz):
                    continue
                if zone_contains(zone, float(wx), float(wy)):
                    continue  # already inside: the breach path handles it
                if zone_boundary_distance_xy(zone, float(wx), float(wy)) < threshold:
                    return True
        return False

    def _evaluate_rules(self):
        for rule_id, rule in self.rules.items():
            if not rule.get("enabled"):
                continue
            effect = str(rule.get("effect", "notify"))
            for vehicle_id, status in self._effective_statuses().items():
                key = (rule_id, int(vehicle_id))
                condition = self._rule_condition(rule_id, rule, int(vehicle_id), status)
                if condition and key not in self._rule_fired:
                    self._rule_fired.add(key)
                    if rule_id == "zone_approach":
                        self.add_event(
                            f"vehicle{vehicle_id} 금지구역 접근 경고 ({rule.get('threshold', 5):g}m 이내)",
                            "warn",
                        )
                    if effect == "notify":
                        continue  # transition alerts already cover notification
                    self.add_event(
                        f"룰 발동: {rule['name']} → vehicle{vehicle_id} {RULE_EFFECT_LABELS[effect]}",
                        "crit",
                    )
                    self.vehicleFailRequested.emit(int(vehicle_id))
                    if effect == "reallocate":
                        now = time.time()
                        if now - self._last_auto_realloc > 30.0:
                            self._last_auto_realloc = now
                            self.reallocateRequested.emit()
                elif not condition and key in self._rule_fired:
                    self._rule_fired.discard(key)

    def _zone_completed(self, spec):
        kind = "keep_in" if self.zone_kind.currentText() == ZONE_KIND_LABELS["keep_in"] else "keep_out"
        zone = {
            "zone_id": self._next_zone_id,
            "kind": kind,
            "name": "",
            "enabled": True,
            "min_alt": None,
            "max_alt": None,
        }
        zone.update(spec or {})
        zone = normalize_zone(zone, fallback_id=self._next_zone_id)
        if zone is None:
            return
        self._next_zone_id += 1
        self.zones.append(zone)
        shape_text = ZONE_SHAPE_LABELS.get(str(zone.get("shape")), "존")
        self.add_event(f"{ZONE_KIND_LABELS[kind]} Z{zone['zone_id']} {tr('추가')} ({shape_text})", "info")
        self._broadcast_zones()

    def manage_zones(self):
        dialog = ZoneManagerDialog(self.zones, self)
        if exec_dialog(dialog) != ACCEPTED:
            return
        cleaned = []
        for index, zone in enumerate(dialog.result_zones()):
            normalized = normalize_zone(zone, fallback_id=index + 1)
            if normalized is not None:
                cleaned.append(normalized)
        self.zones = cleaned
        ids = [int(zone.get("zone_id", 0)) for zone in self.zones]
        self._next_zone_id = (max(ids) + 1) if ids else 1
        self.add_event(f"존 관리 적용 — {len(self.zones)}개", "info")
        self._broadcast_zones()

    def remove_last_zone(self):
        if not self.zones:
            return
        zone = self.zones.pop()
        self.add_event(f"{zone_display_name(zone)} {tr('삭제')}", "info")
        self._broadcast_zones()

    def load_zones(self, zones):
        cleaned = []
        for index, zone in enumerate(zones or []):
            normalized = normalize_zone(zone, fallback_id=index + 1)
            if normalized is not None:
                cleaned.append(normalized)
        self.zones = cleaned
        ids = [int(zone.get("zone_id", 0)) for zone in self.zones]
        self._next_zone_id = (max(ids) + 1) if ids else 1
        self._broadcast_zones()

    def _broadcast_zones(self):
        self.map.set_zones(self.zones)
        self._breached = set()
        self._outside_keep_in = set()
        self.recorder.record("zones", {"zones": self.zones})
        self.zonesChanged.emit([dict(zone) for zone in self.zones])

    def _check_zone_breaches(self):
        enabled_zones = [zone for zone in self.zones if zone.get("enabled", True)]
        if not enabled_zones:
            return
        keep_ins = [zone for zone in enabled_zones if str(zone.get("kind")) == "keep_in"]
        for vehicle_id, status in self.statuses.items():
            wx = status.get("world_x")
            wy = status.get("world_y")
            if wx is None or wy is None:
                continue
            wx, wy = float(wx), float(wy)
            wz = status.get("world_z")
            for zone in enabled_zones:
                if str(zone.get("kind")) != "keep_out":
                    continue
                key = (int(vehicle_id), int(zone.get("zone_id", 0)))
                inside = zone_contains(zone, wx, wy, wz)
                display = zone_display_name(zone)
                if inside and key not in self._breached:
                    self._breached.add(key)
                    self.add_event(f"vehicle{vehicle_id} 금지구역 {display} 침범", "crit")
                elif not inside and key in self._breached:
                    self._breached.discard(key)
                    self.add_event(f"vehicle{vehicle_id} 금지구역 {display} 이탈", "ok")
            if keep_ins:
                inside_any = any(zone_contains(zone, wx, wy, wz) for zone in keep_ins)
                if not inside_any and vehicle_id not in self._outside_keep_in:
                    self._outside_keep_in.add(vehicle_id)
                    self.add_event(f"vehicle{vehicle_id} 운용구역 밖으로 이탈", "crit")
                elif inside_any and vehicle_id in self._outside_keep_in:
                    self._outside_keep_in.discard(vehicle_id)
                    self.add_event(f"vehicle{vehicle_id} 운용구역 복귀", "ok")

    def set_manual_states(self, states):
        new_states = {int(k): str(v) for k, v in (states or {}).items()}
        for vehicle_id, state in new_states.items():
            previous = self.manual_states.get(vehicle_id)
            if previous != state and state in {"failed", "disabled"}:
                self.add_event(f"vehicle{vehicle_id} 수동 상태: {vehicle_state_label(state)}", "warn")
        self.manual_states = new_states
        self._push_statuses()

    def _effective_statuses(self):
        merged = {}
        for vehicle_id, status in self.statuses.items():
            status = dict(status)
            manual = self.manual_states.get(vehicle_id)
            if manual in {"failed", "disabled"}:
                status["state"] = manual
            merged[vehicle_id] = status
        for vehicle_id, manual in self.manual_states.items():
            if vehicle_id not in merged and manual in {"failed", "disabled"}:
                merged[vehicle_id] = {"vehicle_id": vehicle_id, "state": manual}
        return merged

    def _push_statuses(self):
        effective = self._effective_statuses()
        self.map.set_agent_statuses(effective)
        self._refresh_fleet(effective)
        self._refresh_summary(effective)

    def _refresh_map(self):
        self.map.set_mission(self.episodes, self.registry, self.tasks)
        self.map.set_agent_statuses(self._effective_statuses())

    def _select_vehicle(self, vehicle_id):
        vehicle_id = int(vehicle_id)
        self.selected_vehicle = None if self.selected_vehicle == vehicle_id else vehicle_id
        for vid, row in self.fleet_rows.items():
            row.set_selected(vid == self.selected_vehicle)
        self.map.set_selected(self.selected_vehicle)

    def _refresh_fleet(self, effective=None):
        effective = effective if effective is not None else self._effective_statuses()
        vehicle_ids = sorted(set(self.registry) | set(effective))
        for vehicle_id in vehicle_ids:
            row = self.fleet_rows.get(vehicle_id)
            if row is None:
                row = FleetRow(vehicle_id, on_click=self._select_vehicle)
                self.fleet_rows[vehicle_id] = row
                self.fleet_layout.insertWidget(self.fleet_layout.count() - 1, row)
            row.update_status(self.registry.get(vehicle_id, {}), effective.get(vehicle_id, {}))
        for vehicle_id in list(self.fleet_rows):
            if vehicle_id not in vehicle_ids:
                row = self.fleet_rows.pop(vehicle_id)
                row.setParent(None)
                row.deleteLater()

    def _refresh_summary(self, effective=None):
        effective = effective if effective is not None else self._effective_statuses()
        counts = {}
        for status in effective.values():
            state = str(status.get("state", "active"))
            counts[state] = counts.get(state, 0) + 1
        total = len(set(self.registry) | set(effective))
        parts = [f"<span style='color:{THEME['text2']}'>{tr('전체')}</span> <b>{total}</b>"]
        chip_colors = (
            ("active", "green"),
            ("stale", "amber"),
            ("low_battery", "amber"),
            ("failed", "red"),
            ("lost", "red"),
            ("disabled", "text2"),
        )
        for state, color_key in chip_colors:
            if counts.get(state):
                parts.append(
                    f"<span style='color:{THEME[color_key]}'>{vehicle_state_label(state)} {counts[state]}</span>"
                )
        self.summary.setText("  ·  ".join(parts))

    def _process_alerts(self):
        for vehicle_id, status in self.statuses.items():
            state = str(status.get("state", "active"))
            previous = self.prev_states.get(vehicle_id)
            self.prev_states[vehicle_id] = state
            if previous is None or previous == state:
                continue
            if state == "lost":
                self.add_event(f"vehicle{vehicle_id} 신호 손실", "crit")
            elif state == "low_battery":
                remaining = status.get("battery_remaining")
                pct = "" if remaining is None else f" ({float(remaining) * 100.0:.0f}%)"
                self.add_event(f"vehicle{vehicle_id} 저배터리{pct}", "warn")
            elif state == "stale":
                self.add_event(f"vehicle{vehicle_id} 텔레메트리 지연", "warn")
            elif state == "active" and previous in {"lost", "stale"}:
                self.add_event(f"vehicle{vehicle_id} 링크 복구", "ok")

    def add_event(self, message, severity="info"):
        if self._alert_placeholder:
            self.alerts.clear()
            self._alert_placeholder = False
        stamp = time.strftime("%H:%M:%S")
        item = QListWidgetItem(f"{stamp}  {message}")
        item.setForeground(QColor(severity_color(severity)))
        self.alerts.insertItem(0, item)
        while self.alerts.count() > 200:
            self.alerts.takeItem(self.alerts.count() - 1)
        self.recorder.record("event", {"severity": str(severity), "message": str(message)})


class ReplayTab(QWidget):
    SPEEDS = {"1x": 1, "4x": 4, "16x": 16}

    def __init__(self, shared, parent=None):
        super().__init__(parent)
        self.shared = shared
        self.status_frames = []
        self.config_records = []
        self.events = []
        self.t0 = 0.0
        self.duration = 0.0
        self._last_index = -1
        self._config_applied = 0
        self._slider_guard = False
        self._play_timer = QTimer(self)
        self._play_timer.timeout.connect(self._advance)
        self._build_ui()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 16)
        layout.setSpacing(8)
        layout.addWidget(create_page_header(self, "재생", "replay"))

        controls = QHBoxLayout()
        open_btn = QPushButton("기록 열기")
        open_btn.setProperty("variant", "tonal")
        open_btn.clicked.connect(self.open_run)
        self.play_btn = QPushButton("재생")
        self.play_btn.setProperty("variant", "primary")
        self.play_btn.setEnabled(False)
        self.play_btn.clicked.connect(self._toggle_play)
        self.speed = make_combo(list(self.SPEEDS.keys()), "4x")
        self.time_label = QLabel("기록을 불러오세요")
        self.time_label.setFont(mono_font())
        self.time_label.setObjectName("mutedLabel")
        controls.addWidget(open_btn)
        controls.addWidget(self.play_btn)
        controls.addWidget(QLabel("속도"))
        controls.addWidget(self.speed)
        controls.addWidget(self.time_label)
        controls.addStretch(1)
        layout.addLayout(controls)

        self.slider = QSlider(qt_attr(Qt, "Orientation", "Horizontal"))
        self.slider.setEnabled(False)
        self.slider.valueChanged.connect(self._slider_changed)
        layout.addWidget(self.slider)

        splitter = QSplitter()
        layout.addWidget(splitter, 1)
        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(8)
        self.metrics = QLabel("")
        self.metrics.setWordWrap(True)
        self.metrics.setStyleSheet(
            f"background: {THEME['card']}; border-radius: 12px; padding: 12px 14px;"
        )
        left_layout.addWidget(self.metrics)
        events_title = QLabel("이벤트 (더블클릭: 해당 시각으로 이동)")
        events_title.setObjectName("panelTitle")
        left_layout.addWidget(events_title)
        self.event_list = QListWidget()
        self.event_list.setFont(mono_font())
        self.event_list.itemDoubleClicked.connect(self._seek_to_event)
        left_layout.addWidget(self.event_list, 1)
        splitter.addWidget(left)

        self.map = OpsMap()
        splitter.addWidget(self.map)
        splitter.setSizes([430, 980])

    def refresh_theme(self):
        self.metrics.setStyleSheet(
            f"background: {THEME['card']}; border-radius: 12px; padding: 12px 14px;"
        )
        self.map.update()

    def open_run(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "기록 열기", "/tmp/realgazebo_runs", "JSONL (*.jsonl);;모든 파일 (*)"
        )
        if path:
            self.load_run(path)

    def load_run(self, path):
        status_frames = []
        config_records = []
        events = []
        try:
            with open(path, "r", encoding="utf-8") as handle:
                for line in handle:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        record = json.loads(line)
                    except Exception:
                        continue
                    record_type = str(record.get("type", ""))
                    stamp = float(record.get("t", 0.0))
                    if record_type == "status":
                        vehicles = {
                            int(k): dict(v) for k, v in (record.get("vehicles") or {}).items()
                        }
                        status_frames.append((stamp, vehicles))
                    elif record_type in {"registry", "zones", "allocation"}:
                        config_records.append((stamp, record_type, record))
                    elif record_type == "event":
                        events.append(
                            (stamp, str(record.get("severity", "info")), str(record.get("message", "")))
                        )
        except Exception as exc:
            show_error(self, "기록 열기", exc)
            return
        if not status_frames:
            show_error(self, "기록 열기", "재생할 상태 데이터가 없습니다. 기록 중에 상태 모니터가 실행 중이었는지 확인하세요.")
            return

        status_frames.sort(key=lambda item: item[0])
        config_records.sort(key=lambda item: item[0])
        events.sort(key=lambda item: item[0])
        self.status_frames = status_frames
        self.config_records = config_records
        self.events = events
        self.t0 = status_frames[0][0]
        self.duration = status_frames[-1][0] - self.t0

        distances = {}
        previous = {}
        for _stamp, vehicles in status_frames:
            for vehicle_id, status in vehicles.items():
                wx = status.get("world_x")
                wy = status.get("world_y")
                if wx is None or wy is None:
                    continue
                if vehicle_id in previous:
                    px, py = previous[vehicle_id]
                    distances[vehicle_id] = distances.get(vehicle_id, 0.0) + math.hypot(
                        float(wx) - px, float(wy) - py
                    )
                previous[vehicle_id] = (float(wx), float(wy))
        crit_count = sum(1 for _t, severity, _m in events if severity == "crit")
        distance_text = "  ".join(
            f"V{vid} {dist:.0f}m" for vid, dist in sorted(distances.items())
        ) or "-"
        self.metrics.setText(
            f"<b>{os.path.basename(path)}</b><br>"
            f"총 {self.duration:.0f}초 · 프레임 {len(status_frames)}개<br>"
            f"이동 거리: {distance_text}<br>"
            f"알림 {len(events)}건 (위험 {crit_count}건)"
        )

        self.event_list.clear()
        for stamp, severity, message in events:
            item = QListWidgetItem(f"+{stamp - self.t0:6.1f}s  {message}")
            item.setForeground(QColor(severity_color(severity)))
            item.setData(USER_ROLE, stamp)
            self.event_list.addItem(item)

        self._reset_playback_state()
        self.slider.setEnabled(True)
        self.play_btn.setEnabled(True)
        self._slider_guard = True
        self.slider.setRange(0, len(status_frames) - 1)
        self.slider.setValue(0)
        self._slider_guard = False
        self._render_index(0)

    def _reset_playback_state(self):
        self._stop_play()
        self._last_index = -1
        self._config_applied = 0
        self._registry = {}
        self._tasks = []
        self.map.clear_trails()
        self.map.set_assignments({})
        self.map.set_zones([])
        self.map.set_mission({}, {}, [])

    def _apply_config_upto(self, frame_t):
        while self._config_applied < len(self.config_records):
            stamp, record_type, record = self.config_records[self._config_applied]
            if stamp > frame_t:
                break
            if record_type == "registry":
                self._registry = {
                    int(k): dict(v) for k, v in (record.get("registry") or {}).items()
                }
                self.map.set_mission({}, self._registry, self._tasks)
            elif record_type == "zones":
                self.map.set_zones(record.get("zones") or [])
            elif record_type == "allocation":
                self._tasks = list(record.get("tasks") or [])
                assignments = {
                    int(k): [int(t) for t in v]
                    for k, v in (record.get("assignments") or {}).items()
                }
                self.map.set_assignments(assignments)
                self.map.set_mission({}, self._registry, self._tasks)
            self._config_applied += 1

    def _render_index(self, index):
        if not self.status_frames:
            return
        index = max(0, min(int(index), len(self.status_frames) - 1))
        if index < self._last_index:
            self._reset_playback_state()
        frame_t = self.status_frames[index][0]
        self._apply_config_upto(frame_t)
        for frame_index in range(self._last_index + 1, index + 1):
            self.map.set_agent_statuses(self.status_frames[frame_index][1])
        self._last_index = index
        self.time_label.setText(f"+{frame_t - self.t0:.1f}s / {self.duration:.1f}s")

    def _slider_changed(self, value):
        if self._slider_guard:
            return
        self._render_index(value)

    def _seek_to_event(self, item):
        stamp = item.data(USER_ROLE)
        if stamp is None:
            return
        target = 0
        for index, (frame_t, _vehicles) in enumerate(self.status_frames):
            if frame_t <= float(stamp):
                target = index
            else:
                break
        self.slider.setValue(target)

    def _toggle_play(self):
        if self._play_timer.isActive():
            self._stop_play()
            return
        if not self.status_frames:
            return
        if self._last_index >= len(self.status_frames) - 1:
            self.slider.setValue(0)
        self.play_btn.setText(tr("일시정지"))
        self._play_timer.start(500)

    def _stop_play(self):
        self._play_timer.stop()
        self.play_btn.setText(tr("재생"))

    def _advance(self):
        step = self.SPEEDS.get(self.speed.currentText(), 1)
        next_index = self._last_index + step
        if next_index >= len(self.status_frames):
            next_index = len(self.status_frames) - 1
            self._stop_play()
        self.slider.setValue(next_index)


class SimulationTab(QWidget):
    spawnPreviewChanged = Signal(dict)

    def __init__(self, shared, parent=None):
        super().__init__(parent)
        self.shared = shared
        self.preview_entries = []
        self._build_ui()
        self.refresh_preview()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 16)
        layout.setSpacing(8)
        layout.addWidget(create_page_header(self, "시뮬레이션", "simulation"))
        splitter = QSplitter()
        layout.addWidget(splitter, 1)

        controls = QWidget()
        controls_layout = QVBoxLayout(controls)
        splitter.addWidget(controls)

        source_box = QGroupBox("실행 소스")
        source_layout = QGridLayout(source_box)
        self.generated_cb = QCheckBox("YAML 자동 생성")
        self.generated_cb.setChecked(True)
        self.yaml_path = QLineEdit(os.path.join(backend.REPO_ROOT, "src/realgazebo/yaml/example.yaml"))
        browse = QPushButton("찾기")
        browse.clicked.connect(self.browse_yaml)
        self.px4_target = QLineEdit(backend.DEFAULT_PX4_TARGET)
        self.world_combo = make_combo(backend.WORLD_CHOICES, backend.WORLD_CHOICES[0])
        self.unreal_ip = QLineEdit(backend.detect_host_ip())
        self.use_gpu = QCheckBox("GPU")
        self.use_gpu.setChecked(True)
        self.use_gazebo_gui = QCheckBox("Gazebo GUI 표시")
        source_layout.addWidget(self.generated_cb, 0, 0)
        source_layout.addWidget(QLabel("YAML 파일"), 0, 1)
        source_layout.addWidget(self.yaml_path, 0, 2, 1, 3)
        source_layout.addWidget(browse, 0, 5)
        source_layout.addWidget(QLabel("PX4 경로"), 1, 0)
        source_layout.addWidget(self.px4_target, 1, 1, 1, 5)
        source_layout.addWidget(QLabel("월드"), 2, 0)
        source_layout.addWidget(self.world_combo, 2, 1)
        source_layout.addWidget(QLabel("언리얼 IP"), 2, 2)
        source_layout.addWidget(self.unreal_ip, 2, 3)
        source_layout.addWidget(self.use_gpu, 2, 4)
        source_layout.addWidget(self.use_gazebo_gui, 2, 5)
        controls_layout.addWidget(source_box)

        spawn_box = QGroupBox("스폰 배치")
        spawn_layout = QVBoxLayout(spawn_box)
        self.mode_combo = make_combo(["single", "mixed"], "single")
        self.mode_combo.currentTextChanged.connect(self._mode_changed)
        self.vehicle_type = make_combo(backend.SUPPORTED_VEHICLES, "x500")
        self.vehicle_count = make_int_spin(2, 1, 100)
        self.single_x = make_double_spin(0.0, step=0.5)
        self.single_y = make_double_spin(0.0, step=0.5)
        self.single_z = make_double_spin(1.0, step=0.5)
        self.single_yaw = make_double_spin(0.0, minimum=-math.tau, maximum=math.tau, step=0.1)
        self.single_dx = make_double_spin(0.0, step=0.5)
        self.single_dy = make_double_spin(-10.0, step=0.5)
        self.mixed_counts = {
            "x500": make_int_spin(1, 0, 100),
            "rover_ackermann": make_int_spin(1, 0, 100),
            "lc_62": make_int_spin(1, 0, 100),
            "boat": make_int_spin(0, 0, 100),
        }
        self.mixed_air_z = make_double_spin(3.0, step=0.5)
        self.mixed_ground_z = make_double_spin(0.0, step=0.5)
        self.mixed_boat_z = make_double_spin(0.0, step=0.5)
        self.mixed_base_y = make_double_spin(0.0, step=0.5)
        self.mixed_spacing = make_double_spin(-10.0, step=0.5)
        self.mixed_yaw = make_double_spin(0.0, minimum=-math.tau, maximum=math.tau, step=0.1)
        self.lane_x = {
            key: make_double_spin(value, step=0.5)
            for key, value in backend.VEHICLE_LANE_X.items()
        }

        mode_row = QHBoxLayout()
        mode_row.addWidget(QLabel("모드"))
        mode_row.addWidget(self.mode_combo)
        mode_row.addStretch(1)
        spawn_layout.addLayout(mode_row)

        self.single_panel = QWidget()
        single_grid = QGridLayout(self.single_panel)
        single_grid.setContentsMargins(0, 0, 0, 0)
        single_grid.addWidget(QLabel("기체 타입"), 0, 0)
        single_grid.addWidget(self.vehicle_type, 0, 1)
        single_grid.addWidget(QLabel("수량"), 0, 2)
        single_grid.addWidget(self.vehicle_count, 0, 3)
        single_fields = [
            ("시작 X", self.single_x),
            ("시작 Y", self.single_y),
            ("시작 Z", self.single_z),
            ("Yaw", self.single_yaw),
            ("dX", self.single_dx),
            ("dY", self.single_dy),
        ]
        for col, (label, widget) in enumerate(single_fields):
            single_grid.addWidget(QLabel(label), 1, col)
            single_grid.addWidget(widget, 2, col)
        spawn_layout.addWidget(self.single_panel)

        self.mixed_panel = QWidget()
        mixed_grid = QGridLayout(self.mixed_panel)
        mixed_grid.setContentsMargins(0, 0, 0, 0)
        for col, (vehicle_type, spin) in enumerate(self.mixed_counts.items()):
            mixed_grid.addWidget(QLabel(f"{vehicle_type} 수량"), 0, col)
            mixed_grid.addWidget(spin, 1, col)
        mixed_fields = [
            ("항공 Z", self.mixed_air_z),
            ("지상 Z", self.mixed_ground_z),
            ("보트 Z", self.mixed_boat_z),
            ("기준 Y", self.mixed_base_y),
            ("간격 Y", self.mixed_spacing),
            ("Yaw", self.mixed_yaw),
        ]
        for col, (label, widget) in enumerate(mixed_fields):
            mixed_grid.addWidget(QLabel(label), 2, col)
            mixed_grid.addWidget(widget, 3, col)
        for col, (vehicle_type, spin) in enumerate(self.lane_x.items()):
            mixed_grid.addWidget(QLabel(f"{vehicle_type} 레인 X"), 4, col)
            mixed_grid.addWidget(spin, 5, col)
        spawn_layout.addWidget(self.mixed_panel)
        controls_layout.addWidget(spawn_box)
        self._mode_changed()

        buttons = QHBoxLayout()
        refresh = QPushButton("미리보기 새로고침")
        refresh.clicked.connect(self.refresh_preview)
        start = QPushButton("시뮬레이션 시작")
        start.clicked.connect(self.start_simulation)
        stop = QPushButton("시뮬레이션 중지")
        stop.clicked.connect(self.stop_simulation)
        tri = QPushButton("3종 혼합 프리셋")
        tri.clicked.connect(self.apply_trimix)
        self.canary_mode = QCheckBox("카나리 스폰")
        self.canary_mode.setToolTip(
            "첫 번째 차량 1대만 먼저 띄웁니다. 텔레메트리를 확인한 뒤 체크를 해제하고 전체를 시작하세요."
        )
        buttons.addWidget(refresh)
        buttons.addWidget(start)
        buttons.addWidget(stop)
        buttons.addWidget(tri)
        buttons.addWidget(self.canary_mode)
        buttons.addStretch(1)
        controls_layout.addLayout(buttons)
        controls_layout.addStretch(1)

        right = QWidget()
        right_layout = QVBoxLayout(right)
        self.preview = MapPreview()
        self.preview.entriesChanged.connect(self._preview_changed)
        self.preview.editRequested.connect(self.edit_spawn)
        right_layout.addWidget(self.preview, 2)
        self.agent_status = AgentStatusPanel(self.shared)
        self.agent_status.statusesChanged.connect(self.preview.set_agent_statuses)
        right_layout.addWidget(self.agent_status, 1)
        self.log = CommandLog("시뮬레이션 로그")
        right_layout.addWidget(self.log, 1)
        splitter.addWidget(right)
        splitter.setSizes([520, 900])

    def _mode_changed(self, *_args):
        is_single = self.mode_combo.currentText() == "single"
        self.single_panel.setVisible(is_single)
        self.mixed_panel.setVisible(not is_single)
        if hasattr(self, "preview"):
            self.refresh_preview()

    def browse_yaml(self):
        path, _ = QFileDialog.getOpenFileName(self, "YAML 열기", backend.REPO_ROOT, "YAML (*.yaml *.yml);;모든 파일 (*)")
        if path:
            self.yaml_path.setText(path)

    def collect_entries(self):
        if self.mode_combo.currentText() == "single":
            return backend.build_single_spawn_entries(
                count=self.vehicle_count.value(),
                vehicle_type=self.vehicle_type.currentText(),
                spawn_z=self.single_z.value(),
                spawn_x=self.single_x.value(),
                spawn_y=self.single_y.value(),
                spawn_yaw=self.single_yaw.value(),
                spacing_x=self.single_dx.value(),
                spacing_y=self.single_dy.value(),
            )
        counts = {key: spin.value() for key, spin in self.mixed_counts.items()}
        lane_x_map = {key: spin.value() for key, spin in self.lane_x.items()}
        base_y_map = {vehicle_type: self.mixed_base_y.value() for vehicle_type in backend.SUPPORTED_VEHICLES}
        yaw_map = {vehicle_type: self.mixed_yaw.value() for vehicle_type in backend.SUPPORTED_VEHICLES}
        return backend.build_mixed_spawn_entries(
            counts,
            air_spawn_z=self.mixed_air_z.value(),
            ground_spawn_z=self.mixed_ground_z.value(),
            boat_spawn_z=self.mixed_boat_z.value(),
            spacing=self.mixed_spacing.value(),
            lane_x_map=lane_x_map,
            base_y_map=base_y_map,
            yaw_map=yaw_map,
        )

    def refresh_preview(self):
        try:
            self.preview_entries = self.collect_entries()
        except Exception as exc:
            show_error(self, "스폰 배치", exc)
            return
        self.preview.set_spawn_entries(self.preview_entries)
        if hasattr(self, "agent_status"):
            self.preview.set_agent_statuses(self.agent_status.get_statuses())
        self.spawnPreviewChanged.emit(self.preview_registry())

    def _preview_changed(self):
        self.preview_entries = [dict(entry) for entry in self.preview.entries]
        self.spawnPreviewChanged.emit(self.preview_registry())

    def preview_registry(self):
        return backend.registry_from_spawn_entries(self.preview_entries or [])

    def edit_spawn(self, index):
        dialog = SpawnEditDialog(self.preview.entries[index], self)
        if exec_dialog(dialog) == ACCEPTED:
            self.preview.entries[index] = dialog.entry()
            self._preview_changed()
            self.preview.update()

    def _simulation_yaml_path(self):
        name = "realgazebo_gui_mixed.yaml" if self.mode_combo.currentText() == "mixed" else "realgazebo_gui.yaml"
        return os.path.join("/tmp", name)

    def start_simulation(self):
        try:
            if self.generated_cb.isChecked():
                entries = self.preview_entries or self.collect_entries()
                yaml_entries = entries
                if self.canary_mode.isChecked() and len(entries) > 1:
                    # Trim only what gets launched; the planning preview keeps the full fleet.
                    yaml_entries = entries[:1]
                    self.log.append(
                        "[canary] 1대만 스폰합니다 — 텔레메트리 확인 후 카나리를 끄고 전체를 시작하세요."
                    )
                yaml_file = backend.write_yaml_from_spawn_entries(yaml_entries, self.px4_target.text().strip(), self._simulation_yaml_path())
                self.preview_entries = [dict(entry) for entry in entries]
                self.spawnPreviewChanged.emit(self.preview_registry())
                self.log.append(f"[spawn] wrote {yaml_file}")
            else:
                if self.canary_mode.isChecked():
                    self.log.append("[canary] 외부 YAML 모드에서는 카나리 스폰이 적용되지 않습니다.")
                yaml_file = self.yaml_path.text().strip()
                manifest_entries = backend.sync_spawn_manifest_from_yaml(yaml_file)
                self.preview_entries = [
                    {
                        "vehicle_type": entry.get("vehicle_type", "unknown"),
                        "spawn_x": entry.get("spawn_x", 0.0),
                        "spawn_y": entry.get("spawn_y", 0.0),
                        "spawn_z": entry.get("spawn_z", 0.0),
                        "yaw": entry.get("yaw", 0.0),
                    }
                    for entry in manifest_entries
                ]
                self.spawnPreviewChanged.emit(self.preview_registry())
                self.log.append(f"[spawn] manifest synced from {yaml_file}")
            command = backend.build_simulation_command(
                yaml_file,
                self.unreal_ip.text().strip(),
                self.world_combo.currentText(),
                self.use_gpu.isChecked(),
                self.use_gazebo_gui.isChecked(),
            )
        except Exception as exc:
            show_error(self, "시뮬레이션 시작", exc)
            return
        self.log.run(command)
        self.agent_status.refresh_vehicles()
        QTimer.singleShot(7000, self.agent_status.start_monitor)

    def stop_simulation(self):
        try:
            command = backend.build_stop_container_command(self.shared.container_name())
        except Exception as exc:
            show_error(self, "시뮬레이션 중지", exc)
            return
        self.agent_status.stop_monitor()
        self.log.run(command)

    def apply_trimix(self):
        self.mode_combo.setCurrentText("mixed")
        self.mixed_counts["x500"].setValue(1)
        self.mixed_counts["rover_ackermann"].setValue(1)
        self.mixed_counts["lc_62"].setValue(1)
        self.mixed_counts["boat"].setValue(0)
        self.mixed_air_z.setValue(3.0)
        self.mixed_ground_z.setValue(0.0)
        self.mixed_base_y.setValue(0.0)
        self.mixed_spacing.setValue(-10.0)
        self.mixed_yaw.setValue(0.0)
        self.refresh_preview()
        self.log.append("[preset] x500=1, rover_ackermann=1, lc_62=1")


class EpisodeTab(QWidget):
    COLUMNS = ["차량", "모드", "X", "Y", "Z", "Yaw", "유지", "속도", "조향"]
    episodesChanged = Signal(dict, dict)

    def __init__(self, shared, parent=None):
        super().__init__(parent)
        self.shared = shared
        self.registry = {}
        self.episodes = {}
        self.zones = []
        self._suspend = False
        self._build_ui()
        self.refresh_vehicles()

    def set_zones(self, zones):
        cleaned = []
        for index, zone in enumerate(zones or []):
            normalized = normalize_zone(zone, fallback_id=index + 1)
            if normalized is not None:
                cleaned.append(normalized)
        self.zones = cleaned
        self.preview.set_zones(self.zones)

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 16)
        layout.setSpacing(8)
        layout.addWidget(create_page_header(self, "에피소드", "episode"))
        splitter = QSplitter()
        layout.addWidget(splitter, 1)

        left = QWidget()
        left_layout = QVBoxLayout(left)
        splitter.addWidget(left)

        vehicle_box = QGroupBox("에피소드 단계")
        grid = QGridLayout(vehicle_box)
        self.vehicle_id = make_int_spin(1, 1, 100)
        self.mode = make_combo(["position", "rover_direct"], "position")
        self.x = make_double_spin(0.0, step=0.5)
        self.y = make_double_spin(0.0, step=0.5)
        self.z = make_double_spin(3.0, minimum=0.0, step=0.5)
        self.yaw = make_double_spin(0.0, minimum=-math.tau, maximum=math.tau, step=0.1)
        self.hold = make_double_spin(5.0, minimum=0.1, maximum=3600.0, step=0.5)
        self.speed = make_double_spin(1.0, minimum=-20.0, maximum=20.0, step=0.25)
        self.steering = make_double_spin(0.0, minimum=-1.0, maximum=1.0, step=0.05)
        fields = [
            ("차량", self.vehicle_id),
            ("모드", self.mode),
            ("X", self.x),
            ("Y", self.y),
            ("Z", self.z),
            ("Yaw", self.yaw),
            ("유지 시간", self.hold),
            ("속도", self.speed),
            ("조향", self.steering),
        ]
        for index, (label, widget) in enumerate(fields):
            row = index // 3
            col = (index % 3) * 2
            grid.addWidget(QLabel(label), row, col)
            grid.addWidget(widget, row, col + 1)
        add = QPushButton("단계 추가")
        add.clicked.connect(self.add_step)
        update = QPushButton("선택 항목 수정")
        update.clicked.connect(self.update_selected)
        delete = QPushButton("선택 항목 삭제")
        delete.clicked.connect(self.delete_selected)
        use_spawn = QPushButton("스폰 위치 사용")
        use_spawn.clicked.connect(self.use_vehicle_spawn)
        grid.addWidget(add, 3, 0, 1, 2)
        grid.addWidget(update, 3, 2, 1, 2)
        grid.addWidget(delete, 3, 4, 1, 2)
        grid.addWidget(use_spawn, 4, 0, 1, 2)
        left_layout.addWidget(vehicle_box)

        pattern_box = QGroupBox("패턴 생성")
        pattern_grid = QGridLayout(pattern_box)
        self.pattern = make_combo(["hover", "circle", "line", "rectangle", "figure_8", "forward_backward"], "circle")
        self.pattern_apply = make_combo(["append", "replace"], "append")
        self.pattern_radius = make_double_spin(5.0, minimum=0.1, step=0.5)
        self.pattern_width = make_double_spin(8.0, minimum=0.1, step=0.5)
        self.pattern_height = make_double_spin(6.0, minimum=0.1, step=0.5)
        self.pattern_points = make_int_spin(8, 2, 200)
        self.pattern_laps = make_int_spin(1, 1, 100)
        self.pattern_hold = make_double_spin(0.7, minimum=0.1, maximum=3600.0, step=0.1)
        self.pattern_cycles = make_int_spin(3, 1, 100)
        pattern_fields = [
            ("패턴", self.pattern),
            ("적용 방식", self.pattern_apply),
            ("반지름/길이", self.pattern_radius),
            ("너비", self.pattern_width),
            ("높이", self.pattern_height),
            ("점 개수", self.pattern_points),
            ("반복", self.pattern_laps),
            ("유지 시간", self.pattern_hold),
            ("사이클", self.pattern_cycles),
        ]
        for index, (label, widget) in enumerate(pattern_fields):
            row = index // 3
            col = (index % 3) * 2
            pattern_grid.addWidget(QLabel(label), row, col)
            pattern_grid.addWidget(widget, row, col + 1)
        gen = QPushButton("패턴 생성")
        gen.clicked.connect(self.generate_pattern)
        pattern_grid.addWidget(gen, 3, 0, 1, 2)
        left_layout.addWidget(pattern_box)

        play_box = QGroupBox("팀 플레이")
        play_grid = QGridLayout(play_box)
        self.play_kind = make_combo(list(PLAY_LABELS.values()), PLAY_LABELS["area_search"])
        self.play_cx = make_double_spin(0.0, step=1.0)
        self.play_cy = make_double_spin(0.0, step=1.0)
        self.play_w = make_double_spin(30.0, minimum=1.0, step=1.0)
        self.play_h = make_double_spin(20.0, minimum=1.0, step=1.0)
        self.play_alt = make_double_spin(5.0, minimum=1.0, step=0.5)
        self.play_gap = make_double_spin(5.0, minimum=0.5, step=0.5)
        self.play_hold = make_double_spin(2.0, minimum=0.1, step=0.5)
        play_fields = [
            ("플레이", self.play_kind),
            ("중심 X", self.play_cx),
            ("중심 Y", self.play_cy),
            ("너비", self.play_w),
            ("높이/반지름", self.play_h),
            ("고도", self.play_alt),
            ("간격", self.play_gap),
            ("유지", self.play_hold),
        ]
        for index, (label, widget) in enumerate(play_fields):
            row = index // 4
            col = (index % 4) * 2
            play_grid.addWidget(QLabel(label), row, col)
            play_grid.addWidget(widget, row, col + 1)
        play_gen = QPushButton("플레이 생성")
        play_gen.setProperty("variant", "tonal")
        play_gen.setToolTip("공중 차량 전체에 팀 단위 임무를 자동 분배합니다 (기존 단계 교체).")
        play_gen.clicked.connect(self.generate_play)
        self.play_info = QLabel("대상: 공중 차량 자동 선택")
        self.play_info.setObjectName("mutedLabel")
        play_grid.addWidget(play_gen, 2, 0, 1, 2)
        play_grid.addWidget(self.play_info, 2, 2, 1, 6)
        left_layout.addWidget(play_box)

        run_box = QGroupBox("실행")
        run_layout = QGridLayout(run_box)
        self.start_delay = make_double_spin(0.5, minimum=0.0, maximum=3600.0, step=0.1)
        self.auto_exit = QCheckBox("자동 종료")
        self.use_arrival = QCheckBox("도착 판정")
        self.use_arrival.setChecked(True)
        self.use_arrival.setToolTip("waypoint에 실제로 도착해야 유지 시간이 시작됩니다. 끄면 기존 시간 기반 진행을 사용합니다.")
        self.arrival_timeout = make_double_spin(60.0, minimum=0.0, maximum=600.0, step=5.0, decimals=0)
        self.arrival_timeout.setToolTip("이 시간 안에 도착하지 못하면 다음 waypoint로 넘어갑니다. 0이면 제한 없음.")
        run_layout.addWidget(QLabel("시작 지연"), 0, 0)
        run_layout.addWidget(self.start_delay, 0, 1)
        run_layout.addWidget(self.auto_exit, 0, 2)
        run_layout.addWidget(self.use_arrival, 1, 0)
        run_layout.addWidget(QLabel("도착 제한(초)"), 1, 1)
        run_layout.addWidget(self.arrival_timeout, 1, 2)
        buttons = [
            ("차량 새로고침", self.refresh_vehicles),
            ("JSON 가져오기", self.import_json),
            ("JSON 내보내기", self.export_json),
            ("에피소드 실행", self.run_episode),
            ("에피소드 중지", self.stop_episode),
            ("초기화", self.clear_episode),
        ]
        for index, (label, slot) in enumerate(buttons):
            btn = QPushButton(label)
            btn.clicked.connect(slot)
            run_layout.addWidget(btn, 2 + index // 3, index % 3)
        left_layout.addWidget(run_box)
        left_layout.addStretch(1)

        right = QWidget()
        right_layout = QVBoxLayout(right)
        self.table = QTableWidget(0, len(self.COLUMNS))
        self.table.setHorizontalHeaderLabels(self.COLUMNS)
        configure_table(self.table)
        self.table.itemSelectionChanged.connect(self.load_selected_into_form)
        self.table.itemChanged.connect(self._table_changed)
        right_layout.addWidget(self.table, 2)
        map_tools = QHBoxLayout()
        self.waypoint_edit = QCheckBox("웨이포인트 편집")
        self.waypoint_edit.toggled.connect(self.preview_editing_changed)
        map_tools.addWidget(self.waypoint_edit)
        map_hint = QLabel("더블클릭: 추가  드래그: 이동")
        map_hint.setObjectName("mutedLabel")
        map_tools.addWidget(map_hint)
        map_tools.addStretch(1)
        right_layout.addLayout(map_tools)
        self.preview = MapPreview()
        self.preview.waypointAdded.connect(self.add_waypoint_from_map)
        self.preview.waypointMoved.connect(self.move_waypoint_from_map)
        right_layout.addWidget(self.preview, 1)
        self.log = CommandLog("에피소드 로그")
        right_layout.addWidget(self.log, 1)
        splitter.addWidget(right)
        splitter.setSizes([480, 920])

    def refresh_vehicles(self):
        self.registry = backend.load_current_spawn_manifest()
        if self.registry:
            self.log.append(f"[manifest] loaded {len(self.registry)} vehicles")
        else:
            self.log.append("[manifest] no spawn manifest found; manual vehicle ids still work")
        self.refresh_preview()

    def set_preview_registry(self, registry):
        self.registry = {int(k): dict(v) for k, v in (registry or {}).items()}
        self.refresh_preview()

    def set_agent_statuses(self, statuses):
        self.preview.set_agent_statuses(statuses)

    def _row_values(self, row):
        values = []
        for col in range(len(self.COLUMNS)):
            item = self.table.item(row, col)
            values.append("" if item is None else item.text())
        return values

    def _step_from_form(self):
        return {
            "mode": self.mode.currentText(),
            "x": float(self.x.value()),
            "y": float(self.y.value()),
            "z": float(self.z.value()),
            "yaw": float(self.yaw.value()),
            "hold": float(self.hold.value()),
            "speed": float(self.speed.value()),
            "steering": float(self.steering.value()),
        }

    def _insert_row(self, vehicle_id, step):
        row = self.table.rowCount()
        self.table.insertRow(row)
        values = [
            int(vehicle_id),
            step.get("mode", "position"),
            step.get("x", 0.0),
            step.get("y", 0.0),
            step.get("z", 0.0),
            step.get("yaw", 0.0),
            step.get("hold", 5.0),
            step.get("speed", 0.0),
            step.get("steering", 0.0),
        ]
        for col, value in enumerate(values):
            item = QTableWidgetItem(str(value))
            if col == 0:
                item.setTextAlignment(ALIGN_CENTER)
            self.table.setItem(row, col, item)

    def add_step(self):
        self._suspend = True
        self._insert_row(self.vehicle_id.value(), self._step_from_form())
        self._suspend = False
        self.sync_from_table()

    def update_selected(self):
        rows = sorted({index.row() for index in self.table.selectedIndexes()})
        if not rows:
            return
        row = rows[0]
        values = [
            self.vehicle_id.value(),
            self.mode.currentText(),
            self.x.value(),
            self.y.value(),
            self.z.value(),
            self.yaw.value(),
            self.hold.value(),
            self.speed.value(),
            self.steering.value(),
        ]
        self._suspend = True
        for col, value in enumerate(values):
            self.table.setItem(row, col, QTableWidgetItem(str(value)))
        self._suspend = False
        self.sync_from_table()

    def delete_selected(self):
        rows = sorted({index.row() for index in self.table.selectedIndexes()}, reverse=True)
        self._suspend = True
        for row in rows:
            self.table.removeRow(row)
        self._suspend = False
        self.sync_from_table()

    def clear_episode(self):
        self._suspend = True
        self.table.setRowCount(0)
        self._suspend = False
        self.sync_from_table()

    def preview_editing_changed(self, checked):
        if hasattr(self, "preview"):
            self.preview.set_waypoint_editing(bool(checked))

    def use_vehicle_spawn(self):
        entry = self.registry.get(int(self.vehicle_id.value()))
        if not entry:
            return
        self.x.setValue(float(entry.get("spawn_x", 0.0)))
        self.y.setValue(float(entry.get("spawn_y", 0.0)))
        if self.z.value() <= 0.0:
            self.z.setValue(max(1.0, float(entry.get("spawn_z", 0.0))))
        self.yaw.setValue(float(entry.get("yaw", 0.0)))

    def add_waypoint_from_map(self, x, y):
        step = self._step_from_form()
        step["mode"] = "position"
        step["x"] = float(x)
        step["y"] = float(y)
        self._suspend = True
        self._insert_row(self.vehicle_id.value(), step)
        self._suspend = False
        self.sync_from_table()

    def _row_for_step(self, vehicle_id, step_index):
        seen = -1
        for row in range(self.table.rowCount()):
            item = self.table.item(row, 0)
            if item is None:
                continue
            if int(item.text()) == int(vehicle_id):
                seen += 1
                if seen == int(step_index):
                    return row
        return None

    def move_waypoint_from_map(self, vehicle_id, step_index, x, y):
        row = self._row_for_step(vehicle_id, step_index)
        if row is None:
            return
        self._suspend = True
        self.table.setItem(row, 2, QTableWidgetItem(str(float(x))))
        self.table.setItem(row, 3, QTableWidgetItem(str(float(y))))
        self._suspend = False
        self.sync_from_table()

    def _table_changed(self, _item):
        if not self._suspend:
            self.sync_from_table()

    def sync_from_table(self):
        episodes = {}
        try:
            for row in range(self.table.rowCount()):
                vehicle, mode, x, y, z, yaw, hold, speed, steering = self._row_values(row)
                vehicle_id = int(vehicle)
                episodes.setdefault(vehicle_id, []).append(
                    {
                        "mode": str(mode or "position"),
                        "x": float(x),
                        "y": float(y),
                        "z": float(z),
                        "yaw": float(yaw),
                        "hold": float(hold),
                        "speed": float(speed),
                        "steering": float(steering),
                    }
                )
        except Exception as exc:
            self.log.append(f"[table] invalid value: {exc}")
            return
        self.episodes = episodes
        self.refresh_preview()

    def refresh_table_from_episodes(self):
        self._suspend = True
        self.table.setRowCount(0)
        for vehicle_id, steps in sorted(self.episodes.items()):
            for step in steps:
                self._insert_row(vehicle_id, step)
        self._suspend = False
        self.refresh_preview()

    def load_selected_into_form(self):
        rows = sorted({index.row() for index in self.table.selectedIndexes()})
        if not rows:
            return
        try:
            vehicle, mode, x, y, z, yaw, hold, speed, steering = self._row_values(rows[0])
            self.vehicle_id.setValue(int(vehicle))
            self.mode.setCurrentText(mode)
            self.x.setValue(float(x))
            self.y.setValue(float(y))
            self.z.setValue(float(z))
            self.yaw.setValue(float(yaw))
            self.hold.setValue(float(hold))
            self.speed.setValue(float(speed))
            self.steering.setValue(float(steering))
        except Exception:
            pass

    def generate_pattern(self):
        vehicle_id = self.vehicle_id.value()
        vehicle_type = self.registry.get(vehicle_id, {}).get("vehicle_type", "unknown")
        pattern = self.pattern.currentText()
        if pattern not in pattern_names_for_vehicle(vehicle_type):
            if vehicle_type != "unknown":
                show_error(self, "패턴", f"{vehicle_type}에서는 {pattern} 패턴을 사용할 수 없습니다.")
                return
        try:
            if pattern == "hover":
                waypoints = build_hover_waypoints(self.x.value(), self.y.value(), self.z.value(), self.yaw.value(), self.hold.value())
            elif pattern == "circle":
                waypoints = build_circle_waypoints(
                    self.x.value(),
                    self.y.value(),
                    self.z.value(),
                    self.pattern_radius.value(),
                    self.pattern_points.value(),
                    self.pattern_laps.value(),
                    self.pattern_hold.value(),
                )
            elif pattern == "line":
                waypoints = build_line_waypoints(
                    self.x.value(),
                    self.y.value(),
                    self.z.value(),
                    self.pattern_radius.value(),
                    self.yaw.value(),
                    self.pattern_points.value(),
                    self.pattern_hold.value(),
                )
            elif pattern == "rectangle":
                waypoints = build_rectangle_waypoints(
                    self.x.value(),
                    self.y.value(),
                    self.z.value(),
                    self.pattern_width.value(),
                    self.pattern_height.value(),
                    self.yaw.value(),
                    self.pattern_laps.value(),
                    self.pattern_hold.value(),
                )
            elif pattern == "figure_8":
                waypoints = build_figure8_waypoints(
                    self.x.value(),
                    self.y.value(),
                    self.z.value(),
                    self.pattern_radius.value(),
                    self.pattern_points.value(),
                    self.pattern_laps.value(),
                    self.pattern_hold.value(),
                )
            else:
                waypoints = build_forward_backward_waypoints(self.speed.value(), self.pattern_hold.value(), self.pattern_cycles.value())
        except Exception as exc:
            show_error(self, "패턴", exc)
            return

        if self.pattern_apply.currentText() == "replace":
            self.episodes[vehicle_id] = []
        self.episodes.setdefault(vehicle_id, []).extend(waypoints)
        self.refresh_table_from_episodes()
        self.log.append(f"[pattern] {pattern} -> vehicle{vehicle_id}, {len(waypoints)} steps")

    def generate_play(self):
        target_ids = sorted(
            vid
            for vid, entry in self.registry.items()
            if str(entry.get("vehicle_type")) in backend.POSITION_CAPABLE_TYPES
        )
        if not target_ids:
            show_error(
                self,
                "팀 플레이",
                "spawn manifest에 위치 제어 가능 차량이 없습니다. 차량 새로고침 후 다시 시도하세요.",
            )
            return
        kind = self.play_kind.currentText()
        try:
            if kind == PLAY_LABELS["area_search"]:
                episodes = build_area_search_play(
                    self.play_cx.value(), self.play_cy.value(),
                    self.play_w.value(), self.play_h.value(),
                    self.play_alt.value(), self.play_gap.value(),
                    self.play_hold.value(), target_ids,
                )
            elif kind == PLAY_LABELS["perimeter"]:
                episodes = build_perimeter_patrol_play(
                    self.play_cx.value(), self.play_cy.value(),
                    self.play_w.value(), self.play_h.value(),
                    self.play_alt.value(), self.play_hold.value(), 2, target_ids,
                )
            else:
                episodes = build_converge_play(
                    self.play_cx.value(), self.play_cy.value(),
                    self.play_alt.value(), self.play_h.value(),
                    self.play_hold.value(), target_ids,
                )
        except Exception as exc:
            show_error(self, "팀 플레이", exc)
            return
        # A play replaces the whole team's plan: clear every target first so a
        # vehicle left out of this play doesn't keep stale waypoints.
        for vehicle_id in target_ids:
            self.episodes[int(vehicle_id)] = []
        for vehicle_id, steps in episodes.items():
            self.episodes[int(vehicle_id)] = steps
        self.refresh_table_from_episodes()
        total = sum(len(steps) for steps in episodes.values())
        self.play_info.setText("대상: " + ", ".join(f"V{v}" for v in sorted(episodes)))
        self.log.append(f"[play] {kind} → {len(episodes)}대 / {total}단계 생성")

    def validate(self):
        active = {vehicle_id: steps for vehicle_id, steps in self.episodes.items() if steps}
        if not active:
            raise ValueError("Add at least one episode step.")
        manifest_present = bool(self.registry)
        for vehicle_id, steps in sorted(active.items()):
            if manifest_present and vehicle_id not in self.registry:
                raise ValueError(f"vehicle{vehicle_id} is not present in the current spawn manifest.")
            vehicle_type = self.registry.get(vehicle_id, {}).get("vehicle_type", "unknown")
            rover_like = vehicle_type in backend.ROVER_TYPES or any(
                str(step.get("mode", "position")) == "rover_direct" for step in steps
            )
            for index, step in enumerate(steps, start=1):
                mode = str(step.get("mode", "position"))
                if float(step.get("hold", 0.0)) <= 0.0:
                    raise ValueError(f"vehicle{vehicle_id} step {index}: hold must be > 0.")
                if mode not in {"position", "rover_direct"}:
                    raise ValueError(f"vehicle{vehicle_id} step {index}: unsupported mode {mode}.")
                if rover_like and mode != "rover_direct":
                    raise ValueError(f"vehicle{vehicle_id} step {index}: rover must use rover_direct.")
                if not rover_like and mode != "position":
                    raise ValueError(f"vehicle{vehicle_id} step {index}: position-capable vehicles must use position mode.")
                if mode == "position" and float(step.get("z", 0.0)) < 0.0:
                    raise ValueError(f"vehicle{vehicle_id} step {index}: Z must be >= 0.")
                if mode == "position" and zone_blocks_task(
                    self.zones,
                    float(step.get("x", 0.0)),
                    float(step.get("y", 0.0)),
                    float(step.get("z", 0.0)),
                ):
                    raise ValueError(
                        f"vehicle{vehicle_id} step {index}: 금지/운용구역 제약 위반 — "
                        "waypoint를 옮기거나 운영 탭 존 관리에서 해당 존을 끄세요."
                    )

    def payload(self):
        self.sync_from_table()
        self.validate()
        return backend.build_episode_payload(self.episodes, self.registry)

    def run_episode(self):
        try:
            path = backend.write_episode_json(self.payload())
            cmd = backend.build_episode_run_command(
                path,
                self.start_delay.value(),
                self.auto_exit.isChecked(),
                self.shared.use_docker(),
                self.shared.container_name(),
                use_arrival=self.use_arrival.isChecked(),
                arrival_timeout=self.arrival_timeout.value(),
            )
        except Exception as exc:
            show_error(self, "에피소드 실행", exc)
            return
        self.log.run(cmd)

    def stop_episode(self):
        try:
            cmd = backend.build_episode_stop_command(self.shared.use_docker(), self.shared.container_name())
        except Exception as exc:
            show_error(self, "에피소드 중지", exc)
            return
        self.log.run(cmd)

    def export_json(self):
        try:
            payload = self.payload()
        except Exception as exc:
            show_error(self, "에피소드 내보내기", exc)
            return
        path, _ = QFileDialog.getSaveFileName(self, "에피소드 저장", "/tmp/episode.json", "JSON (*.json);;모든 파일 (*)")
        if not path:
            return
        backend.write_episode_json(payload, path)
        self.log.append(f"[episode] saved {path}")

    def import_json(self):
        path, _ = QFileDialog.getOpenFileName(self, "에피소드 열기", "/tmp", "JSON (*.json);;모든 파일 (*)")
        if not path:
            return
        try:
            payload = backend.load_episode_json(path)
            episodes, registry = backend.normalize_episode_payload(payload)
        except Exception as exc:
            show_error(self, "에피소드 가져오기", exc)
            return
        self.episodes = episodes
        self.registry.update(registry)
        self.refresh_table_from_episodes()
        self.log.append(f"[episode] loaded {path}")

    def load_external_episodes(self, payload, source_name="external"):
        episodes, registry = backend.normalize_episode_payload(payload)
        self.episodes = episodes
        self.registry.update(registry)
        self.refresh_table_from_episodes()
        self.log.append(f"[episode] loaded from {source_name}")

    def refresh_preview(self):
        self.preview.set_mission(self.episodes, self.registry)
        self.episodesChanged.emit(self.episodes, self.registry)


class CoaDialog(QDialog):
    """AIP-style course-of-action picker: alternative reallocation plans side by side."""

    def __init__(self, coa_options, parent=None):
        super().__init__(parent)
        self.setWindowTitle("재할당 대응안 선택")
        layout = QVBoxLayout(self)
        intro = QLabel("상황에 대한 대응안입니다. 지표를 비교하고 하나를 선택해 적용하세요.")
        intro.setObjectName("mutedLabel")
        layout.addWidget(intro)

        cards = QHBoxLayout()
        cards.setSpacing(10)
        self.radios = []
        for index, option in enumerate(coa_options):
            card = QWidget()
            card.setObjectName("coaCard")
            card.setAttribute(WA_STYLED_BACKGROUND, True)
            card.setStyleSheet(
                f"QWidget#coaCard {{ background: {THEME['card']}; border-radius: 12px; }}"
            )
            card_layout = QVBoxLayout(card)
            radio = QRadioButton(option["title"])
            radio.setChecked(index == 0)
            self.radios.append(radio)
            result = option["result"]
            metrics = option["metrics"]
            assigned = sum(len(v) for v in result.assignments.values())
            lines = [
                f"배정 <b>{assigned}</b>건 · 미배정 <b>{len(result.unassigned)}</b>건",
                f"총 거리 <b>{metrics['total_distance_m']:.0f}</b> m",
                f"예상 완료 <b>{metrics['estimated_makespan_s']:.0f}</b> s",
                f"부하 편차 {metrics['load_spread']:.2f}",
            ]
            if option.get("dropped"):
                lines.append(
                    f"<span style='color:{THEME['red']}'>포기: "
                    + ", ".join(f"T{t}" for t in option["dropped"])
                    + "</span>"
                )
            routes = [
                f"V{vid} → " + (", ".join(f"T{t}" for t in tids) if tids else "-")
                for vid, tids in sorted(result.assignments.items())
                if tids
            ]
            body = QLabel(
                f"<span style='color:{THEME['text2']}'>{option['desc']}</span><br><br>"
                + "<br>".join(lines)
                + "<br><br><span style='font-family:monospace'>"
                + "<br>".join(routes[:6])
                + "</span>"
            )
            body.setTextFormat(qt_attr(Qt, "TextFormat", "RichText"))
            body.setWordWrap(True)
            card_layout.addWidget(radio)
            card_layout.addWidget(body)
            card_layout.addStretch(1)
            cards.addWidget(card, 1)
        layout.addLayout(cards, 1)

        buttons = QDialogButtonBox(DIALOG_OK | DIALOG_CANCEL)
        ok_button = buttons.button(DIALOG_OK)
        cancel_button = buttons.button(DIALOG_CANCEL)
        if ok_button:
            ok_button.setText("적용")
            ok_button.setProperty("variant", "primary")
        if cancel_button:
            cancel_button.setText("취소")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.resize(max(760, 320 * len(coa_options)), 640)
        translate_widget_tree(self)

    def selected_index(self):
        for index, radio in enumerate(self.radios):
            if radio.isChecked():
                return index
        return 0


class AllocationTab(QWidget):
    COLUMNS = ["작업", "X", "Y", "Z", "유지", "우선순위", "시작(s)", "마감(s)", "필요 기체", "상태"]
    STATUS_COL = 9
    VEHICLE_COLUMNS = ["차량", "타입", "상태", "배터리", "시작 X", "시작 Y"]
    allocationChanged = Signal(dict, list)
    eventLogged = Signal(str, str)
    vehicleStatesChanged = Signal(dict)
    zonesChanged = Signal(list)

    def __init__(self, shared, episode_tab: EpisodeTab, status_provider=None, parent=None):
        super().__init__(parent)
        self.shared = shared
        self.episode_tab = episode_tab
        self.status_provider = status_provider
        self.registry = {}
        self.vehicle_states = {}
        self.zones = []
        self.last_problem = None
        self.last_result = None
        # The most recently APPLIED plan; survives invalidate_result so the
        # local-repair COA can still reference what is currently executing.
        self.committed_problem = None
        self.committed_result = None
        self._suspend = False
        self._build_ui()
        self.refresh_vehicles()

    def set_zones(self, zones):
        self.zones = [dict(zone) for zone in (zones or [])]
        self.preview.set_zones(self.zones)

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 16)
        layout.setSpacing(8)
        layout.addWidget(create_page_header(self, "작업 할당", "allocation"))
        splitter = QSplitter()
        layout.addWidget(splitter, 1)

        left = QWidget()
        left_layout = QVBoxLayout(left)
        splitter.addWidget(left)

        task_box = QGroupBox("작업")
        grid = QGridLayout(task_box)
        self.task_id = make_int_spin(1, 1, 100000)
        self.task_x = make_double_spin(0.0, step=0.5)
        self.task_y = make_double_spin(0.0, step=0.5)
        self.task_z = make_double_spin(10.0, minimum=0.0, step=0.5)
        self.task_hold = make_double_spin(5.0, minimum=0.1, maximum=3600.0, step=0.5)
        self.task_priority = make_double_spin(1.0, minimum=0.0, maximum=1000.0, step=0.5)
        self.task_earliest = make_double_spin(0.0, minimum=0.0, maximum=36000.0, step=5.0, decimals=0)
        self.task_earliest.setToolTip("이 시각(초) 이전에는 시작하지 않습니다. 0 = 제한 없음.")
        self.task_latest = make_double_spin(0.0, minimum=0.0, maximum=36000.0, step=5.0, decimals=0)
        self.task_latest.setToolTip("이 시각(초)까지 도착해야 합니다. 0 = 제한 없음. (cbba가 일정 계산에 반영)")
        self.required_type = make_combo(["", "x500", "lc_62", "boat", "공중", "지상", "수상"], "")
        self.required_type.setToolTip("특정 기체 타입 또는 도메인(공중/지상/수상)으로 후보를 제한합니다.")
        self.task_status = make_combo(list(TASK_STATUS_LABELS.values()), TASK_STATUS_LABELS["pending"])
        fields = [
            ("작업", self.task_id),
            ("X", self.task_x),
            ("Y", self.task_y),
            ("Z", self.task_z),
            ("유지 시간", self.task_hold),
            ("우선순위", self.task_priority),
            ("시작 가능(s)", self.task_earliest),
            ("마감(s)", self.task_latest),
            ("필요 기체", self.required_type),
            ("상태", self.task_status),
        ]
        for index, (label, widget) in enumerate(fields):
            row = index // 2
            col = (index % 2) * 2
            grid.addWidget(QLabel(label), row, col)
            grid.addWidget(widget, row, col + 1)
        add = QPushButton("작업 추가")
        add.clicked.connect(self.add_task)
        update = QPushButton("선택 수정")
        update.clicked.connect(self.update_selected_task)
        delete = QPushButton("선택 삭제")
        delete.clicked.connect(self.delete_selected)
        pending = QPushButton("대기 처리")
        pending.clicked.connect(lambda: self.set_selected_task_status("pending"))
        done = QPushButton("완료 처리")
        done.clicked.connect(lambda: self.set_selected_task_status("done"))
        failed = QPushButton("실패 처리")
        failed.clicked.connect(lambda: self.set_selected_task_status("failed"))
        grid.addWidget(add, 5, 0)
        grid.addWidget(update, 5, 1)
        grid.addWidget(delete, 5, 2)
        grid.addWidget(pending, 6, 0)
        grid.addWidget(done, 6, 1)
        grid.addWidget(failed, 6, 2)
        left_layout.addWidget(task_box)

        vehicle_box = QGroupBox("에이전트 상태")
        vehicle_layout = QVBoxLayout(vehicle_box)
        self.vehicle_table = QTableWidget(0, len(self.VEHICLE_COLUMNS))
        self.vehicle_table.setHorizontalHeaderLabels(self.VEHICLE_COLUMNS)
        configure_table(self.vehicle_table)
        self.vehicle_table.setSelectionMode(SINGLE_SELECTION)
        vehicle_layout.addWidget(self.vehicle_table)
        vehicle_buttons = QHBoxLayout()
        sync_status = QPushButton("상태 동기화")
        sync_status.clicked.connect(self.sync_agent_statuses)
        mark_active = QPushButton("정상")
        mark_active.clicked.connect(lambda: self.set_selected_vehicle_state("active"))
        mark_failed = QPushButton("실패")
        mark_failed.clicked.connect(lambda: self.set_selected_vehicle_state("failed"))
        mark_disabled = QPushButton("제외")
        mark_disabled.clicked.connect(lambda: self.set_selected_vehicle_state("disabled"))
        vehicle_buttons.addWidget(sync_status)
        vehicle_buttons.addWidget(mark_active)
        vehicle_buttons.addWidget(mark_failed)
        vehicle_buttons.addWidget(mark_disabled)
        vehicle_layout.addLayout(vehicle_buttons)
        left_layout.addWidget(vehicle_box)

        algo_box = QGroupBox("알고리즘")
        algo_layout = QGridLayout(algo_box)
        self.algorithm = make_combo(list_algorithm_names(), list_algorithm_names()[0] if list_algorithm_names() else "")
        self.algorithm.currentTextChanged.connect(self.load_algorithm_defaults)
        self.max_tasks = make_int_spin(0, 0, 1000)
        self.options = QPlainTextEdit()
        self.options.setFixedHeight(150)
        self.options.setFont(mono_font())
        self.restart_on_reassign = QCheckBox("재할당 후 실행")
        self.restart_on_reassign.setChecked(True)
        self.energy_aware = QCheckBox("에너지 인지 할당")
        self.energy_aware.setToolTip("배터리로 완주할 수 없는 작업은 후보에서 제외합니다.")
        self.zone_constraint = QCheckBox("존 제약 적용")
        self.zone_constraint.setChecked(True)
        self.zone_constraint.setToolTip("활성 금지구역 안(또는 운용구역 밖)의 작업을 배정 대상에서 제외합니다.")
        algo_layout.addWidget(QLabel("알고리즘"), 0, 0)
        algo_layout.addWidget(self.algorithm, 0, 1)
        algo_layout.addWidget(QLabel("차량당 최대 작업"), 1, 0)
        algo_layout.addWidget(self.max_tasks, 1, 1)
        algo_layout.addWidget(QLabel("옵션 JSON"), 2, 0, 1, 2)
        algo_layout.addWidget(self.options, 3, 0, 1, 2)
        buttons = QHBoxLayout()
        refresh = QPushButton("차량 새로고침")
        refresh.clicked.connect(self.refresh_vehicles)
        allocate = QPushButton("할당 실행")
        allocate.clicked.connect(self.allocate)
        precheck = QPushButton("사전 검사")
        precheck.clicked.connect(self.precheck)
        reallocate = QPushButton("재할당")
        reallocate.clicked.connect(self.reallocate)
        build = QPushButton("에피소드 생성")
        build.clicked.connect(self.build_episodes)
        run = QPushButton("할당 결과 실행")
        run.clicked.connect(self.run_allocation)
        save = QPushButton("시나리오 저장")
        save.clicked.connect(self.save_scenario)
        load = QPushButton("시나리오 열기")
        load.clicked.connect(self.load_scenario)
        buttons.addWidget(refresh)
        buttons.addWidget(allocate)
        buttons.addWidget(precheck)
        buttons.addWidget(reallocate)
        buttons.addWidget(build)
        buttons.addWidget(run)
        buttons.addWidget(save)
        buttons.addWidget(load)
        algo_layout.addLayout(buttons, 4, 0, 1, 2)
        algo_layout.addWidget(self.restart_on_reassign, 5, 0)
        algo_layout.addWidget(self.energy_aware, 5, 1)
        algo_layout.addWidget(self.zone_constraint, 6, 0, 1, 2)
        left_layout.addWidget(algo_box)
        left_layout.addStretch(1)

        right = QWidget()
        right_layout = QVBoxLayout(right)
        self.table = QTableWidget(0, len(self.COLUMNS))
        self.table.setHorizontalHeaderLabels(self.COLUMNS)
        configure_table(self.table)
        self.table.itemSelectionChanged.connect(self.load_selected_task_into_form)
        self.table.itemChanged.connect(lambda _item: self.on_task_table_changed())
        right_layout.addWidget(self.table, 2)
        map_tools = QHBoxLayout()
        self.map_edit = QCheckBox("맵 편집")
        map_tools.addWidget(self.map_edit)
        map_tools.addStretch(1)
        right_layout.addLayout(map_tools)
        self.preview = MapPreview()
        self.map_edit.toggled.connect(self.preview_editing_changed)
        self.preview.taskAdded.connect(self.add_task_from_map)
        self.preview.taskMoved.connect(self.move_task_from_map)
        right_layout.addWidget(self.preview, 1)
        self.sparkline = ResidualSparkline()
        right_layout.addWidget(self.sparkline)
        self.result = QPlainTextEdit()
        self.result.setReadOnly(True)
        self.result.setFont(mono_font())
        right_layout.addWidget(self.result, 1)
        self.log = CommandLog("할당 로그")
        right_layout.addWidget(self.log, 1)
        splitter.addWidget(right)
        splitter.setSizes([500, 900])

        self.load_algorithm_defaults()
        unavailable = get_unavailable_algorithms()
        for name, reason in unavailable.items():
            self.log.append(f"[algorithm] {name} unavailable: {reason}")

    def refresh_vehicles(self):
        self.registry = backend.load_current_spawn_manifest()
        for vehicle_id in self.registry:
            self.vehicle_states.setdefault(int(vehicle_id), "active")
        eligible = [vid for vid, entry in self.registry.items() if entry.get("vehicle_type") in backend.POSITION_CAPABLE_TYPES]
        self.log.append(f"[manifest] vehicles={len(self.registry)}, position-capable={len(eligible)}")
        self.sync_agent_statuses(silent=True)
        self.update_vehicle_table()
        self.refresh_preview()

    def set_preview_registry(self, registry):
        self.registry = {int(k): dict(v) for k, v in (registry or {}).items()}
        for vehicle_id in self.registry:
            self.vehicle_states.setdefault(int(vehicle_id), "active")
        self.update_vehicle_table()
        self.refresh_preview()

    def set_agent_statuses(self, statuses):
        self.preview.set_agent_statuses(statuses)
        self.update_vehicle_table()

    def sync_agent_statuses(self, silent=False):
        if self.status_provider is None:
            if not silent:
                self.log.append("[status] 상태 모니터가 연결되어 있지 않습니다.")
            return
        statuses = self.status_provider.get_statuses()
        for vehicle_id, status in statuses.items():
            state = vehicle_state_code(status.get("state", "active"))
            if self.vehicle_states.get(int(vehicle_id)) in {"failed", "disabled"}:
                continue
            self.vehicle_states[int(vehicle_id)] = state
        self.update_vehicle_table()
        self.refresh_preview()
        self.vehicleStatesChanged.emit(dict(self.vehicle_states))
        if not silent:
            self.log.append(f"[status] synced {len(statuses)} vehicles")

    def selected_vehicle_id(self):
        rows = sorted({index.row() for index in self.vehicle_table.selectedIndexes()})
        if not rows:
            return None
        item = self.vehicle_table.item(rows[0], 0)
        if item is None:
            return None
        return int(str(item.text()).replace("vehicle", ""))

    def set_selected_vehicle_state(self, state):
        vehicle_id = self.selected_vehicle_id()
        if vehicle_id is None:
            return
        self.vehicle_states[int(vehicle_id)] = vehicle_state_code(state)
        self.invalidate_result()
        self.update_vehicle_table()
        self.refresh_preview()
        self.vehicleStatesChanged.emit(dict(self.vehicle_states))

    def mark_vehicle_failed(self, vehicle_id):
        """Rule-engine entry point: flag a vehicle failed without operator clicks."""
        vehicle_id = int(vehicle_id)
        if self.vehicle_states.get(vehicle_id) == "failed":
            return
        self.vehicle_states[vehicle_id] = "failed"
        self.update_vehicle_table()
        self.refresh_preview()
        self.log.append(f"[rule] vehicle{vehicle_id} marked failed by rule")
        self.vehicleStatesChanged.emit(dict(self.vehicle_states))

    def update_vehicle_table(self):
        statuses = self.status_provider.get_statuses() if self.status_provider is not None else {}
        vehicle_ids = sorted(set(self.registry) | set(self.vehicle_states) | set(statuses))
        self.vehicle_table.setRowCount(len(vehicle_ids))
        for row, vehicle_id in enumerate(vehicle_ids):
            entry = self.registry.get(int(vehicle_id), {})
            status = statuses.get(int(vehicle_id), {})
            state = self.vehicle_states.get(int(vehicle_id), status.get("state", "active"))
            remaining = status.get("battery_remaining")
            battery = "-" if remaining is None else f"{float(remaining) * 100.0:.0f}%"
            start_x, start_y = self._vehicle_start_xy(int(vehicle_id), entry, status)
            values = [
                f"vehicle{vehicle_id}",
                entry.get("vehicle_type", "unknown"),
                vehicle_state_label(state),
                battery,
                f"{start_x:.2f}",
                f"{start_y:.2f}",
            ]
            for col, value in enumerate(values):
                item = QTableWidgetItem(str(value))
                if col == 2:
                    item.setForeground(QColor(vehicle_state_color(state)))
                elif col == 3 and remaining is not None:
                    item.setForeground(QColor(battery_color(remaining)))
                self.vehicle_table.setItem(row, col, item)

    def _vehicle_start_xy(self, vehicle_id, entry, status=None):
        status = status or {}
        if status.get("world_x") is not None and status.get("world_y") is not None:
            return float(status["world_x"]), float(status["world_y"])
        return float(entry.get("spawn_x", 0.0)), float(entry.get("spawn_y", 0.0))

    def load_algorithm_defaults(self):
        name = self.algorithm.currentText()
        if not name:
            self.options.setPlainText("{}")
            return
        try:
            defaults = get_algorithm_default_options(name)
        except Exception as exc:
            self.options.setPlainText("{}")
            self.log.append(f"[algorithm] defaults unavailable: {exc}")
            return
        defaults.pop("max_tasks_per_vehicle", None)
        self.options.setPlainText(json.dumps(defaults, indent=2))

    def next_task_id(self):
        used = set()
        for row in range(self.table.rowCount()):
            try:
                used.add(int(self.table.item(row, 0).text()))
            except Exception:
                pass
        task_id = 1
        while task_id in used:
            task_id += 1
        return task_id

    def _task_values_from_form(self):
        return [
            self.task_id.value(),
            self.task_x.value(),
            self.task_y.value(),
            self.task_z.value(),
            self.task_hold.value(),
            self.task_priority.value(),
            self.task_earliest.value(),
            self.task_latest.value(),
            self.required_type.currentText(),
            self.task_status.currentText(),
        ]

    def add_task(self):
        row = self.table.rowCount()
        self.table.insertRow(row)
        self._suspend = True
        for col, value in enumerate(self._task_values_from_form()):
            self.table.setItem(row, col, QTableWidgetItem(str(value)))
        self._suspend = False
        self.task_id.setValue(self.next_task_id())
        self.invalidate_result()
        self.refresh_preview()

    def update_selected_task(self):
        rows = sorted({index.row() for index in self.table.selectedIndexes()})
        if not rows:
            return
        row = rows[0]
        self._suspend = True
        for col, value in enumerate(self._task_values_from_form()):
            self.table.setItem(row, col, QTableWidgetItem(str(value)))
        self._suspend = False
        self.invalidate_result()
        self.refresh_preview()

    def load_selected_task_into_form(self):
        rows = sorted({index.row() for index in self.table.selectedIndexes()})
        if not rows:
            return
        try:
            values = []
            for col in range(len(self.COLUMNS)):
                item = self.table.item(rows[0], col)
                values.append("" if item is None else item.text())
            self.task_id.setValue(int(values[0]))
            self.task_x.setValue(float(values[1]))
            self.task_y.setValue(float(values[2]))
            self.task_z.setValue(float(values[3]))
            self.task_hold.setValue(float(values[4]))
            self.task_priority.setValue(float(values[5]))
            self.task_earliest.setValue(float(values[6] or 0.0))
            self.task_latest.setValue(float(values[7] or 0.0))
            self.required_type.setCurrentText(str(values[8]))
            self.task_status.setCurrentText(task_status_label(values[9] if len(values) > 9 else "pending"))
        except Exception:
            pass

    def load_tasks(self, tasks):
        self._suspend = True
        self.table.setRowCount(0)
        for task in tasks:
            row = self.table.rowCount()
            self.table.insertRow(row)
            values = [
                int(task.get("task_id", 0)),
                float(task.get("x", 0.0)),
                float(task.get("y", 0.0)),
                float(task.get("z", 0.0)),
                float(task.get("hold_s", 5.0)),
                float(task.get("priority", 1.0)),
                float(task.get("earliest_s", 0.0)),
                float(task.get("latest_s", 0.0)),
                str(task.get("required_vehicle_type", "")),
                task_status_label(task.get("status", "pending")),
            ]
            for col, value in enumerate(values):
                self.table.setItem(row, col, QTableWidgetItem(str(value)))
        self._suspend = False
        self.task_id.setValue(self.next_task_id())

    def delete_selected(self):
        rows = sorted({index.row() for index in self.table.selectedIndexes()}, reverse=True)
        for row in rows:
            self.table.removeRow(row)
        self.invalidate_result()
        self.refresh_preview()

    def set_selected_task_status(self, status):
        rows = sorted({index.row() for index in self.table.selectedIndexes()})
        if not rows:
            return
        self._suspend = True
        for row in rows:
            self.table.setItem(row, self.STATUS_COL, QTableWidgetItem(task_status_label(status)))
        self._suspend = False
        self.invalidate_result()
        self.refresh_preview()

    def preview_editing_changed(self, checked):
        self.preview.set_task_editing(bool(checked))

    def add_task_from_map(self, x, y):
        self.task_x.setValue(float(x))
        self.task_y.setValue(float(y))
        self.add_task()

    def move_task_from_map(self, task_id, x, y):
        for row in range(self.table.rowCount()):
            item = self.table.item(row, 0)
            if item is not None and int(item.text()) == int(task_id):
                self._suspend = True
                self.table.setItem(row, 1, QTableWidgetItem(str(float(x))))
                self.table.setItem(row, 2, QTableWidgetItem(str(float(y))))
                self._suspend = False
                self.invalidate_result()
                self.refresh_preview()
                return

    def read_tasks(self) -> List[dict]:
        tasks = []
        seen = set()
        for row in range(self.table.rowCount()):
            values = []
            for col in range(len(self.COLUMNS)):
                item = self.table.item(row, col)
                values.append("" if item is None else item.text())
            task_id = int(values[0])
            if task_id in seen:
                raise ValueError(f"Duplicate task id: {task_id}")
            seen.add(task_id)
            tasks.append(
                {
                    "task_id": task_id,
                    "x": float(values[1]),
                    "y": float(values[2]),
                    "z": float(values[3]),
                    "hold_s": float(values[4]),
                    "priority": float(values[5]),
                    "earliest_s": float(values[6] or 0.0),
                    "latest_s": float(values[7] or 0.0),
                    "task_type": "visit",
                    "required_vehicle_type": str(values[8]).strip(),
                    "status": task_status_code(values[9] if len(values) > 9 else "pending"),
                }
            )
        return tasks

    def build_problem(self):
        raw_tasks = self.read_tasks()
        active_tasks = [task for task in raw_tasks if task_status_code(task.get("status")) != "done"]
        if not active_tasks:
            raise ValueError("Add at least one task.")

        zone_excluded = []
        if self.zone_constraint.isChecked() and self.zones:
            allowed_tasks = []
            for task in active_tasks:
                if zone_blocks_task(
                    self.zones, float(task["x"]), float(task["y"]), float(task["z"])
                ):
                    zone_excluded.append(int(task["task_id"]))
                else:
                    allowed_tasks.append(task)
            active_tasks = allowed_tasks
        if not active_tasks:
            raise ValueError(
                "존 제약으로 모든 작업이 제외되었습니다. 존을 조정하거나 '존 제약 적용'을 끄세요."
            )

        vehicles = []
        excluded = []
        statuses = self.status_provider.get_statuses() if self.status_provider is not None else {}
        for vehicle_id in sorted(self.registry):
            entry = self.registry[vehicle_id]
            vehicle_type = str(entry.get("vehicle_type", "unknown"))
            if vehicle_type not in backend.POSITION_CAPABLE_TYPES:
                excluded.append(f"vehicle{vehicle_id}:type")
                continue
            state = vehicle_state_code(self.vehicle_states.get(int(vehicle_id), statuses.get(int(vehicle_id), {}).get("state", "active")))
            if state in INACTIVE_VEHICLE_STATES:
                excluded.append(f"vehicle{vehicle_id}:{vehicle_state_label(state)}")
                continue
            start_x, start_y = self._vehicle_start_xy(int(vehicle_id), entry, statuses.get(int(vehicle_id), {}))
            vehicles.append(
                VehicleInfo(
                    vehicle_id=int(vehicle_id),
                    vehicle_type=vehicle_type,
                    spawn_x=float(start_x),
                    spawn_y=float(start_y),
                    spawn_z=float(entry.get("spawn_z", 0.0)),
                    yaw=float(entry.get("yaw", 0.0)),
                    max_tasks=int(self.max_tasks.value()),
                    metadata={
                        "model_index": int(entry.get("model_index", int(vehicle_id) - 1)),
                        "runtime_spawn_x": float(entry.get("spawn_x", 0.0)),
                        "runtime_spawn_y": float(entry.get("spawn_y", 0.0)),
                        "runtime_spawn_z": float(entry.get("spawn_z", 0.0)),
                        "state": state,
                        "battery_remaining": statuses.get(int(vehicle_id), {}).get("battery_remaining"),
                    },
                )
            )
        if not vehicles:
            raise ValueError("No position-capable vehicles are available. Spawn x500, lc_62, or boat first.")

        tasks = [
            Task(
                task_id=task["task_id"],
                x=task["x"],
                y=task["y"],
                z=task["z"],
                hold_s=task["hold_s"],
                priority=task["priority"],
                task_type=task["task_type"],
                required_vehicle_type=task["required_vehicle_type"],
                earliest_s=float(task.get("earliest_s", 0.0)),
                latest_s=float(task.get("latest_s", 0.0)),
            )
            for task in active_tasks
        ]
        try:
            options = json.loads(self.options.toPlainText().strip() or "{}")
        except Exception as exc:
            raise ValueError(f"Invalid options JSON: {exc}") from exc
        if not isinstance(options, dict):
            raise ValueError("Options JSON must be an object.")
        options["max_tasks_per_vehicle"] = int(self.max_tasks.value())
        options["energy_aware"] = bool(self.energy_aware.isChecked())
        problem = AllocationProblem(
            tasks=tasks,
            vehicles=vehicles,
            position_frame="world_xy_local_z",
            metadata={
                "zone_excluded_tasks": zone_excluded,
                "excluded_vehicle_ids": excluded,
                "max_tasks_per_vehicle": int(self.max_tasks.value()),
                "task_statuses": {int(task["task_id"]): task_status_code(task.get("status")) for task in raw_tasks},
            },
        )
        return problem, options

    def format_result(self, problem, result):
        lines = [
            f"Algorithm: {result.algorithm}",
            f"Score: {result.score:.3f}",
            f"Assigned tasks: {result.meta.get('assigned_task_count', 0)}",
            f"Unassigned tasks: {len(result.unassigned)}",
            f"Runtime(ms): {result.meta.get('runtime_ms', 0.0)}",
        ]
        metrics = allocation_metrics(problem, result)
        lines.extend(
            [
                f"Total distance(m): {metrics['total_distance_m']:.2f}",
                f"Estimated makespan(s): {metrics['estimated_makespan_s']:.1f}",
                f"Load spread: {metrics['load_spread']:.2f}",
            ]
        )
        if "murd_rounds" in result.meta:
            lines.append(f"Batch rounds: {result.meta.get('murd_rounds', 0)}")
        if "iterations_total" in result.meta:
            lines.append(f"MURDTAP iterations: {result.meta.get('iterations_total', 0)}")
        excluded = problem.metadata.get("excluded_vehicle_ids", [])
        if excluded:
            lines.append("Excluded: " + ", ".join(str(item) for item in excluded))
        zone_excluded = problem.metadata.get("zone_excluded_tasks") or []
        if zone_excluded:
            lines.append("존 제외 작업: " + ", ".join(f"T{t}" for t in zone_excluded))
        for vehicle in problem.vehicles:
            assigned = result.assignments.get(int(vehicle.vehicle_id), [])
            task_text = ", ".join(f"T{task_id}" for task_id in assigned) if assigned else "-"
            lines.append(f"vehicle{vehicle.vehicle_id} ({vehicle.vehicle_type}) -> {task_text}")
        if result.unassigned:
            lines.append("Unassigned -> " + ", ".join(f"T{task_id}" for task_id in result.unassigned))
        return "\n".join(lines)

    def allocate(self):
        try:
            problem, options = self.build_problem()
            algorithm = get_algorithm(self.algorithm.currentText())
            result = algorithm.solve(problem, options)
        except Exception as exc:
            show_error(self, "작업 할당", exc)
            return False
        self.last_problem = problem
        self.last_result = result
        self.committed_problem = problem
        self.committed_result = result
        text = self.format_result(problem, result)
        text += self._optimality_gap_text(problem, result, options)
        self.result.setPlainText(text)
        self._update_convergence(result)
        self.apply_assignment_statuses(result)
        self.log.append(f"[allocation] completed with {result.algorithm}")
        self.eventLogged.emit(
            f"할당 실행 ({result.algorithm}) — 배정 {result.meta.get('assigned_task_count', 0)}건"
            + (f", 미배정 {len(result.unassigned)}건" if result.unassigned else ""),
            "warn" if result.unassigned else "info",
        )
        self.refresh_preview()
        return True

    def _optimality_gap_text(self, problem, result, options):
        if "hungarian" not in list_algorithm_names():
            return ""
        try:
            my_cost = route_score(problem, result.assignments, options)
            if result.algorithm == "hungarian":
                return "\n기준: 헝가리안 기준선 (라운드 최적; 차량당 1작업 문제에서는 전역 최적)"
            reference = get_algorithm("hungarian").solve(problem, dict(options))
            ref_cost = route_score(problem, reference.assignments, options)
            gap = (my_cost - ref_cost) / max(abs(ref_cost), 1e-9) * 100.0
            my_assigned = sum(len(v) for v in result.assignments.values())
            ref_assigned = sum(len(v) for v in reference.assignments.values())
            lines = f"\n헝가리안 기준선 비용: {ref_cost:.2f} (라운드 최적)"
            if my_assigned != ref_assigned:
                lines += (
                    f"\n기준선 대비: {gap:+.1f}% — 주의: 배정 수가 다릅니다"
                    f" ({my_assigned} vs {ref_assigned}건), 비용 비교는 참고용입니다"
                )
            else:
                lines += f"\n기준선 대비: {gap:+.1f}%"
            return lines
        except Exception as exc:
            return f"\n최적성 갭 계산 실패: {exc}"

    def _update_convergence(self, result):
        history = []
        try:
            rounds = result.meta.get("round_debug") or []
            if rounds:
                richest = max(rounds, key=lambda entry: len(entry.get("residual_history") or []))
                history = richest.get("residual_history") or []
        except Exception:
            history = []
        self.sparkline.set_history(history)

    def apply_assignment_statuses(self, result):
        assigned_ids = {
            int(task_id)
            for task_ids in (result.assignments or {}).values()
            for task_id in task_ids
        }
        self._suspend = True
        for row in range(self.table.rowCount()):
            item = self.table.item(row, 0)
            status_item = self.table.item(row, self.STATUS_COL)
            if item is None:
                continue
            current = task_status_code(status_item.text() if status_item else "pending")
            if current == "done":
                continue
            task_id = int(item.text())
            next_status = "assigned" if task_id in assigned_ids else "pending"
            self.table.setItem(row, self.STATUS_COL, QTableWidgetItem(task_status_label(next_status)))
        self._suspend = False

    def _zone_warnings(self, tasks):
        warnings = []
        enabled = [zone for zone in self.zones if zone.get("enabled", True)]
        keep_ins = [zone for zone in enabled if str(zone.get("kind")) == "keep_in"]
        for task in tasks:
            task_x = float(task.get("x", 0.0))
            task_y = float(task.get("y", 0.0))
            task_z = float(task.get("z", 0.0))
            for zone in enabled:
                if str(zone.get("kind")) != "keep_out":
                    continue
                if zone_contains(zone, task_x, task_y, task_z):
                    warnings.append(
                        f"T{task.get('task_id')}가 금지구역 {zone_display_name(zone)} 안에 있습니다."
                    )
            if keep_ins and not any(
                zone_contains(zone, task_x, task_y, task_z) for zone in keep_ins
            ):
                warnings.append(f"T{task.get('task_id')}가 운용구역 밖에 있습니다.")
        return warnings

    def _route_zone_warnings(self):
        """Flag planned routes whose legs cross an enabled keep-out zone."""
        problem = self.last_problem or self.committed_problem
        result = self.last_result if self.last_problem is not None else self.committed_result
        if problem is None or result is None:
            return []
        keep_outs = [
            zone for zone in self.zones
            if zone.get("enabled", True) and str(zone.get("kind")) == "keep_out"
        ]
        if not keep_outs:
            return []
        task_lookup = {int(task.task_id): task for task in problem.tasks}
        vehicles = {int(v.vehicle_id): v for v in problem.vehicles}
        warnings = []
        seen = set()
        for vehicle_id, task_ids in result.assignments.items():
            vehicle = vehicles.get(int(vehicle_id))
            if vehicle is None or not task_ids:
                continue
            x, y = float(vehicle.spawn_x), float(vehicle.spawn_y)
            for task_id in task_ids:
                task = task_lookup.get(int(task_id))
                if task is None:
                    continue
                for zone in keep_outs:
                    key = (int(vehicle_id), int(zone.get("zone_id", 0)))
                    if key in seen:
                        continue
                    if segment_intersects_zone(zone, x, y, float(task.x), float(task.y)):
                        seen.add(key)
                        warnings.append(
                            f"vehicle{vehicle_id} 경로가 금지구역 {zone_display_name(zone)}을(를) 통과합니다."
                        )
                x, y = float(task.x), float(task.y)
        return warnings

    def _window_warnings(self):
        warnings = []
        problem, result = self.last_problem, self.last_result
        if problem is None or result is None:
            return warnings
        vehicles = {int(v.vehicle_id): v for v in problem.vehicles}
        task_lookup = {int(t.task_id): t for t in problem.tasks}
        for vehicle_id, task_ids in result.assignments.items():
            vehicle = vehicles.get(int(vehicle_id))
            if vehicle is None or not task_ids:
                continue
            path = [task_lookup[int(t)] for t in task_ids if int(t) in task_lookup]
            arrivals, _ok = path_schedule(vehicle, path)
            for task, arrival in zip(path, arrivals):
                latest = float(getattr(task, "latest_s", 0.0) or 0.0)
                if latest > 0.0 and arrival > latest:
                    warnings.append(
                        f"vehicle{vehicle_id}/T{task.task_id} 도착 예상 {arrival:.0f}s가 마감 {latest:.0f}s를 초과합니다."
                    )
        return warnings

    def precheck(self):
        try:
            tasks = self.read_tasks()
            errors, warnings = validate_task_set(tasks, min_spacing=1.0)
            warnings.extend(self._zone_warnings(tasks))
            warnings.extend(self._route_zone_warnings())
            warnings.extend(self._window_warnings())
            lines = ["사전 검사 결과"]
            if errors:
                lines.append("")
                lines.append("오류")
                lines.extend(f"- {item}" for item in errors)
            if warnings:
                lines.append("")
                lines.append("경고")
                lines.extend(f"- {item}" for item in warnings)
            if self.last_problem is not None and self.last_result is not None:
                conflict_warnings = allocation_conflict_warnings(self.last_problem, self.last_result)
                if conflict_warnings:
                    lines.append("")
                    lines.append("할당 경로 충돌 가능성")
                    lines.extend(f"- {item}" for item in conflict_warnings)
            if not errors and not warnings and (self.last_result is None or not allocation_conflict_warnings(self.last_problem, self.last_result)):
                lines.append("- 발견된 문제가 없습니다.")
            self.result.setPlainText("\n".join(lines))
            if errors:
                show_error(self, "사전 검사", "\n".join(errors))
        except Exception as exc:
            show_error(self, "사전 검사", exc)

    def reallocate(self):
        self.sync_agent_statuses(silent=True)
        coa_options = self._build_coa_options()
        if not coa_options:
            return False
        dialog = CoaDialog(coa_options, self)
        if exec_dialog(dialog) != ACCEPTED:
            self.log.append("[reallocation] cancelled by operator")
            return False
        return self._apply_coa(coa_options[dialog.selected_index()])

    def _solve_current_algorithm(self, problem, options):
        return get_algorithm(self.algorithm.currentText()).solve(problem, dict(options))

    def _coa_entry(self, title, desc, problem, result, options):
        return {
            "title": title,
            "desc": desc,
            "problem": problem,
            "result": result,
            "metrics": allocation_metrics(problem, result),
            "score": float(route_score(problem, result.assignments, options)),
            "dropped": [],
        }

    def _build_coa_options(self):
        try:
            problem, options = self.build_problem()
        except Exception as exc:
            show_error(self, "재할당", exc)
            return None
        coa_options = []
        try:
            # COA 1: global re-auction of every pending task.
            result_global = self._solve_current_algorithm(problem, options)
            coa_options.append(
                self._coa_entry(
                    tr("전역 재할당"),
                    "모든 미완료 작업을 활성 차량 전체에 처음부터 다시 배정합니다.",
                    problem,
                    result_global,
                    options,
                )
            )

            # COA 2: local repair — keep healthy vehicles' routes, reassign orphans only.
            if self.committed_result is not None:
                active_ids = {int(v.vehicle_id) for v in problem.vehicles}
                task_ids = {int(t.task_id) for t in problem.tasks}
                task_lookup = {int(t.task_id): t for t in problem.tasks}
                kept = {}
                for vehicle_id, tids in self.committed_result.assignments.items():
                    if int(vehicle_id) in active_ids:
                        kept[int(vehicle_id)] = [int(t) for t in tids if int(t) in task_ids]
                kept_all = {t for tids in kept.values() for t in tids}
                orphaned = [t for t in problem.tasks if int(t.task_id) not in kept_all]
                if orphaned and kept_all:
                    sub_vehicles = []
                    for vehicle in problem.vehicles:
                        vehicle_id = int(vehicle.vehicle_id)
                        route = kept.get(vehicle_id, [])
                        limit = max(0, int(getattr(vehicle, "max_tasks", 0)))
                        if limit and len(route) >= limit:
                            continue
                        if route:
                            tail = task_lookup[route[-1]]
                            tail_x, tail_y = float(tail.x), float(tail.y)
                        else:
                            tail_x, tail_y = float(vehicle.spawn_x), float(vehicle.spawn_y)
                        sub_vehicles.append(
                            dataclass_replace(
                                vehicle,
                                spawn_x=tail_x,
                                spawn_y=tail_y,
                                max_tasks=(limit - len(route)) if limit else 0,
                            )
                        )
                    if sub_vehicles:
                        sub_problem = AllocationProblem(
                            tasks=orphaned,
                            vehicles=sub_vehicles,
                            position_frame=problem.position_frame,
                            metadata=dict(problem.metadata),
                        )
                        sub_result = self._solve_current_algorithm(sub_problem, options)
                        merged = {
                            int(v.vehicle_id): list(kept.get(int(v.vehicle_id), []))
                            for v in problem.vehicles
                        }
                        for vehicle_id, tids in sub_result.assignments.items():
                            merged[int(vehicle_id)] = merged.get(int(vehicle_id), []) + [int(t) for t in tids]
                        merged_result = AllocationResult(
                            algorithm=f"{self.algorithm.currentText()}+repair",
                            assignments=merged,
                            score=float(route_score(problem, merged, options)),
                            unassigned=sorted(int(t) for t in sub_result.unassigned),
                            meta={
                                "assigned_task_count": sum(len(v) for v in merged.values()),
                                "unassigned_task_count": len(sub_result.unassigned),
                                "runtime_ms": sub_result.meta.get("runtime_ms", 0.0),
                                "coa": "local_repair",
                            },
                        )
                        coa_options.append(
                            self._coa_entry(
                                tr("국소 수리"),
                                "정상 차량의 기존 배정은 그대로 두고, 주인 잃은 작업만 경로 끝에서 재배정합니다.",
                                problem,
                                merged_result,
                                options,
                            )
                        )

            # COA 3: shed the lowest-priority quartile and solve the rest.
            if len(problem.tasks) >= 2:
                by_priority = sorted(problem.tasks, key=lambda t: (float(t.priority), -int(t.task_id)))
                drop_count = max(1, len(problem.tasks) // 4)
                dropped_ids = sorted(int(t.task_id) for t in by_priority[:drop_count])
                reduced = [t for t in problem.tasks if int(t.task_id) not in set(dropped_ids)]
                if reduced:
                    reduced_problem = AllocationProblem(
                        tasks=reduced,
                        vehicles=problem.vehicles,
                        position_frame=problem.position_frame,
                        metadata=dict(problem.metadata),
                    )
                    result_reduced = self._solve_current_algorithm(reduced_problem, options)
                    entry = self._coa_entry(
                        tr("저순위 축소"),
                        f"우선순위가 낮은 작업 {drop_count}건을 포기해 완료 시간을 앞당깁니다.",
                        reduced_problem,
                        result_reduced,
                        options,
                    )
                    entry["dropped"] = dropped_ids
                    coa_options.append(entry)
        except Exception as exc:
            show_error(self, "재할당", exc)
            return None
        return coa_options

    def _apply_coa(self, chosen):
        problem = chosen["problem"]
        result = chosen["result"]
        self.last_problem = problem
        self.last_result = result
        self.committed_problem = problem
        self.committed_result = result
        text = self.format_result(problem, result)
        if chosen.get("dropped"):
            text += "\n포기한 작업: " + ", ".join(f"T{t}" for t in chosen["dropped"])
        self.result.setPlainText(text)
        self._update_convergence(result)
        self.apply_assignment_statuses(result)
        self.log.append(f"[reallocation] applied COA: {chosen['title']}")
        self.eventLogged.emit(
            f"재할당 적용 — {chosen['title']} (배정 {sum(len(v) for v in result.assignments.values())}건)",
            "warn",
        )
        self.refresh_preview()
        if self.build_episodes():
            if self.restart_on_reassign.isChecked():
                self.episode_tab.stop_episode()
                QTimer.singleShot(1200, self.episode_tab.run_episode)
                self.log.append("[reallocation] episode restart requested")
            return True
        return False

    def save_scenario(self):
        try:
            payload = build_scenario_payload(
                registry=self.registry,
                tasks=self.read_tasks(),
                algorithm=self.algorithm.currentText(),
                max_tasks=self.max_tasks.value(),
                options_text=self.options.toPlainText(),
                vehicle_states=self.vehicle_states,
                zones=self.zones,
            )
        except Exception as exc:
            show_error(self, "시나리오 저장", exc)
            return
        path, _ = QFileDialog.getSaveFileName(
            self,
            "시나리오 저장",
            "/tmp/realgazebo_scenario.json",
            "JSON (*.json);;모든 파일 (*)",
        )
        if not path:
            return
        try:
            save_scenario(path, payload)
        except Exception as exc:
            show_error(self, "시나리오 저장", exc)
            return
        self.log.append(f"[scenario] saved {path}")

    def load_scenario(self):
        path, _ = QFileDialog.getOpenFileName(self, "시나리오 열기", "/tmp", "JSON (*.json);;모든 파일 (*)")
        if not path:
            return
        try:
            payload = load_scenario(path)
        except Exception as exc:
            show_error(self, "시나리오 열기", exc)
            return
        self.registry = payload["registry"] or self.registry
        self.vehicle_states = payload["vehicle_states"]
        self.set_zones(payload.get("zones"))
        self.zonesChanged.emit([dict(zone) for zone in self.zones])
        if payload["algorithm"]:
            self.algorithm.setCurrentText(payload["algorithm"])
        self.max_tasks.setValue(payload["max_tasks_per_vehicle"])
        self.options.setPlainText(payload["options_text"])
        self.load_tasks(payload["tasks"])
        self.update_vehicle_table()
        self.invalidate_result()
        self.refresh_preview()
        self.vehicleStatesChanged.emit(dict(self.vehicle_states))
        self.log.append(f"[scenario] loaded {path}")

    def build_episodes(self):
        if self.last_problem is None or self.last_result is None:
            if not self.allocate():
                return False
        try:
            payload = build_episodes_from_allocation(self.last_problem, self.last_result)
            self.episode_tab.load_external_episodes(payload, source_name=f"allocation:{self.last_result.algorithm}")
        except Exception as exc:
            show_error(self, "에피소드 생성", exc)
            return False
        self.log.append("[allocation] converted to episode steps")
        return True

    def run_allocation(self):
        if self.build_episodes():
            self.episode_tab.run_episode()
            self.log.append("[allocation] episode started")

    def invalidate_result(self):
        self.last_problem = None
        self.last_result = None

    def on_task_table_changed(self):
        if self._suspend:
            return
        self.invalidate_result()
        self.refresh_preview()

    def refresh_preview(self):
        try:
            tasks = self.read_tasks()
        except Exception:
            tasks = []
        episodes = {}
        if self.last_problem is not None and self.last_result is not None:
            try:
                assigned_by_task = {
                    int(task_id): int(vehicle_id)
                    for vehicle_id, task_ids in self.last_result.assignments.items()
                    for task_id in task_ids
                }
                tasks = [
                    dict(task, assigned_vehicle_id=assigned_by_task.get(int(task.get("task_id", 0))))
                    for task in tasks
                ]
                payload = build_episodes_from_allocation(self.last_problem, self.last_result)
                episodes, _runtime = backend.normalize_episode_payload(payload)
            except Exception:
                episodes = {}
        self.preview.set_mission(episodes, self.registry, tasks)
        if self.status_provider is not None:
            self.preview.set_agent_statuses(self.status_provider.get_statuses())
        assignments = dict(self.last_result.assignments) if self.last_result is not None else {}
        self.allocationChanged.emit(assignments, list(tasks))
        self._recolor_task_rows()

    def _recolor_task_rows(self):
        prev = self._suspend
        self._suspend = True
        for row in range(self.table.rowCount()):
            item = self.table.item(row, self.STATUS_COL)
            if item is not None:
                item.setForeground(QColor(task_status_color(item.text())))
        self._suspend = prev


COPILOT_SYSTEM_PROMPT = (
    "당신은 RealGazebo 멀티 차량 시뮬레이션 콘솔의 임무 자문 코파일럿입니다. "
    "사용자가 제공하는 상황 스냅샷(차량 상태, 작업, 할당, 존, 알림)을 근거로 한국어로 간결하게 답하세요. "
    "직접 상태를 바꿀 수 없으므로, 조작이 필요하면 실제 UI를 지칭해 안내하세요 "
    "(예: 작업 할당 탭의 '재할당' 버튼, 운영 탭의 '룰 설정'). "
    "알고리즘은 auction/cbba/hungarian/murdtap이 있으며 cbba가 대부분의 경우 가장 좋은 경로를 만듭니다. "
    "추측은 추측이라고 밝히고, 근거는 스냅샷의 수치를 인용하세요."
)


class CopilotTab(QWidget):
    def __init__(self, shared, ops_tab, allocation_tab, parent=None):
        super().__init__(parent)
        self.shared = shared
        self.ops_tab = ops_tab
        self.allocation_tab = allocation_tab
        self.history = []
        self._results = queue.Queue()
        self._busy = False
        self._build_ui()
        self._poll = QTimer(self)
        self._poll.timeout.connect(self._drain_results)
        self._poll.start(200)
        self._report_readiness()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 16)
        layout.setSpacing(8)
        layout.addWidget(create_page_header(self, "코파일럿", "copilot"))
        self.chat = QTextEdit()
        self.chat.setReadOnly(True)
        layout.addWidget(self.chat, 1)
        input_row = QHBoxLayout()
        self.input = QLineEdit()
        self.input.setPlaceholderText("임무 상황에 대해 질문하세요 — 예: 지금 함대 상태 요약해줘")
        self.input.returnPressed.connect(self.send)
        self.send_btn = QPushButton("보내기")
        self.send_btn.setProperty("variant", "primary")
        self.send_btn.clicked.connect(self.send)
        input_row.addWidget(self.input, 1)
        input_row.addWidget(self.send_btn)
        layout.addLayout(input_row)
        self.status = QLabel("")
        self.status.setObjectName("mutedLabel")
        layout.addWidget(self.status)

    def _report_readiness(self):
        problems = []
        try:
            import importlib.util

            if importlib.util.find_spec("anthropic") is None:
                problems.append("anthropic 패키지 없음 (python3 -m pip install --user anthropic)")
        except Exception:
            pass
        if not os.environ.get("ANTHROPIC_API_KEY"):
            problems.append("ANTHROPIC_API_KEY 환경 변수 없음")
        if problems:
            self.status.setText("설정 필요: " + " · ".join(problems) + " — 자세한 방법은 ? 도움말 참고")
        else:
            self.status.setText("준비됨 · 모델: claude-sonnet-5 · 읽기 전용 자문")

    def _append_chat(self, speaker, text, color):
        self.chat.append(f"<b style='color:{color}'>{speaker}</b><br>{text}<br>")

    def _mission_context(self):
        lines = ["[현재 임무 스냅샷]"]
        statuses = self.ops_tab._effective_statuses()
        registry = self.ops_tab.registry
        for vehicle_id in sorted(set(registry) | set(statuses)):
            entry = registry.get(vehicle_id, {})
            status = statuses.get(vehicle_id, {})
            battery = status.get("battery_remaining")
            battery_text = "?" if battery is None else f"{float(battery) * 100:.0f}%"
            wx, wy = status.get("world_x"), status.get("world_y")
            pos = "위치 미수신" if wx is None else f"({float(wx):.1f}, {float(wy or 0):.1f})"
            lines.append(
                f"- vehicle{vehicle_id} {entry.get('vehicle_type', '?')} "
                f"상태={vehicle_state_label(status.get('state', 'active'))} 배터리={battery_text} {pos}"
            )
        try:
            tasks = self.allocation_tab.read_tasks()
        except Exception:
            tasks = []
        if tasks:
            lines.append(f"작업 {len(tasks)}건:")
            for task in tasks[:20]:
                window = ""
                if task.get("earliest_s") or task.get("latest_s"):
                    window = f" 시간창[{task.get('earliest_s', 0):.0f}~{task.get('latest_s', 0):.0f}s]"
                lines.append(
                    f"- T{task['task_id']} ({task['x']:.0f},{task['y']:.0f}) "
                    f"우선순위{task['priority']:.0f} 상태={task['status']}{window}"
                )
        result = self.allocation_tab.last_result or self.allocation_tab.committed_result
        if result is not None:
            routes = ", ".join(
                f"V{vid}→[{','.join('T' + str(t) for t in tids)}]"
                for vid, tids in sorted(result.assignments.items())
                if tids
            )
            lines.append(f"마지막 할당({result.algorithm}): {routes or '없음'} / 미배정 {len(result.unassigned)}건")
        if self.ops_tab.zones:
            lines.append(
                "존: " + ", ".join(
                    f"Z{z.get('zone_id')}({ZONE_KIND_LABELS.get(str(z.get('kind')), '?')})"
                    for z in self.ops_tab.zones
                )
            )
        alert_count = self.ops_tab.alerts.count()
        if alert_count and not self.ops_tab._alert_placeholder:
            lines.append("최근 알림:")
            for index in range(min(8, alert_count)):
                lines.append("- " + self.ops_tab.alerts.item(index).text())
        return "\n".join(lines)[:6000]

    def send(self):
        if self._busy:
            return
        text = self.input.text().strip()
        if not text:
            return
        self.input.clear()
        self._append_chat("나", text, THEME["blue_soft"])
        context = self._mission_context()
        messages = list(self.history) + [
            {"role": "user", "content": f"{context}\n\n[질문]\n{text}"}
        ]
        self.history.append({"role": "user", "content": text})
        self._busy = True
        self.send_btn.setEnabled(False)
        self.status.setText("코파일럿이 생각 중입니다…")
        worker = threading.Thread(target=self._worker, args=(messages,), daemon=True)
        worker.start()

    def _worker(self, messages):
        try:
            import anthropic

            client = anthropic.Anthropic()
            response = client.messages.create(
                model="claude-sonnet-5",
                max_tokens=1024,
                system=COPILOT_SYSTEM_PROMPT,
                messages=messages,
            )
            answer = "".join(
                block.text for block in response.content if getattr(block, "type", "") == "text"
            ).strip() or "(빈 응답)"
        except Exception as exc:
            answer = f"[오류] {exc}"
        self._results.put(answer)

    def _drain_results(self):
        try:
            answer = self._results.get_nowait()
        except queue.Empty:
            return
        self._busy = False
        self.send_btn.setEnabled(True)
        self._append_chat("코파일럿", answer.replace("\n", "<br>"), THEME["green"])
        if not answer.startswith("[오류]"):
            self.history.append({"role": "assistant", "content": answer})
            self.history = self.history[-12:]
        self._report_readiness()


class SystemTab(QWidget):
    def __init__(self, shared, parent=None):
        super().__init__(parent)
        self.shared = shared
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 16)
        layout.setSpacing(8)
        layout.addWidget(create_page_header(self, "시스템", "system"))
        buttons = QHBoxLayout()
        docker_ps = QPushButton("컨테이너 목록")
        docker_ps.clicked.connect(lambda: self.log.run("docker ps"))
        docker_logs = QPushButton("컨테이너 로그")
        docker_logs.clicked.connect(self.logs)
        submodule = QPushButton("submodule 상태")
        submodule.clicked.connect(lambda: self.log.run(f"cd {backend.q(backend.REPO_ROOT)} && git submodule status"))
        stack_check = QPushButton("스택 점검")
        stack_check.setProperty("variant", "tonal")
        stack_check.setToolTip("컨테이너 상태, ROS 토픽 수, 차량별 PX4 하트비트를 순서대로 점검합니다.")
        stack_check.clicked.connect(self.run_stack_check)
        bench = QPushButton("알고리즘 벤치마크")
        bench.setToolTip("Gazebo 없이 무작위 시나리오로 4개 할당 알고리즘을 비교합니다 (수십 초 소요).")
        bench.clicked.connect(
            lambda: self.log.run(
                f"cd {backend.q(backend.REPO_ROOT)} && "
                "python3 scripts/benchmark_allocation.py --vehicles 3,5 --tasks 8,15 "
                "--instances 3 --out /tmp/benchmark_results.csv"
            )
        )
        tests = QPushButton("테스트 실행")
        tests.setToolTip("scripts/tests/의 회귀 테스트 전체를 실행합니다.")
        tests.clicked.connect(
            lambda: self.log.run(
                f"cd {backend.q(backend.REPO_ROOT)} && python3 scripts/tests/run_tests.py"
            )
        )
        buttons.addWidget(docker_ps)
        buttons.addWidget(docker_logs)
        buttons.addWidget(submodule)
        buttons.addWidget(stack_check)
        buttons.addWidget(bench)
        buttons.addWidget(tests)
        buttons.addStretch(1)
        layout.addLayout(buttons)
        self.log = CommandLog("시스템 로그")
        layout.addWidget(self.log, 1)

    def logs(self):
        container = self.shared.container_name()
        if not container:
            show_error(self, "Docker 로그", "Docker 컨테이너 이름이 필요합니다.")
            return
        self.log.run(f"docker logs -f {backend.q(container)}")

    def run_stack_check(self):
        try:
            registry = backend.load_current_spawn_manifest()
            vehicle_ids = sorted(registry.keys()) or [1]
            command = backend.build_stack_check_command(vehicle_ids, self.shared.container_name())
        except Exception as exc:
            show_error(self, "스택 점검", exc)
            return
        self.log.run(command)


class SharedSettings(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("topBar")
        self.setAttribute(WA_STYLED_BACKGROUND, True)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(20, 10, 20, 10)
        layout.setSpacing(10)
        brand_dot = QLabel("●")
        brand_dot.setObjectName("brandDot")
        brand = QLabel("RealGazebo")
        brand.setObjectName("brandLabel")
        self.use_docker_cb = QCheckBox("Docker 사용")
        self.use_docker_cb.setChecked(True)
        self.container = QLineEdit("realgazebo")
        self.container.setFixedWidth(max(160, int(90 * app_font_scale())))
        self.theme_combo = make_combo(list(THEME_LABELS.keys()), list(THEME_LABELS.keys())[0])
        self.theme_combo.setFixedWidth(max(110, int(68 * app_font_scale())))
        self.font_scale = make_combo(FONT_SCALE_OPTIONS.keys(), DEFAULT_FONT_SCALE_LABEL)
        self.font_scale.setFixedWidth(max(90, int(52 * app_font_scale())))
        self.language_combo = make_combo(list(LANGS.values()), LANGS.get(current_language(), "한국어"))
        self.language_combo.setFixedWidth(max(120, int(72 * app_font_scale())))
        self.host_ip = QLabel(f"{tr('호스트 IP')}: {backend.detect_host_ip()}")
        self.host_ip.setObjectName("mutedLabel")
        self.qt_label = QLabel(QT_API)
        self.qt_label.setObjectName("mutedLabel")
        container_label = QLabel("컨테이너")
        container_label.setObjectName("mutedLabel")
        theme_label = QLabel("테마")
        theme_label.setObjectName("mutedLabel")
        font_label = QLabel("글자 크기")
        font_label.setObjectName("mutedLabel")
        language_label = QLabel("언어")
        language_label.setObjectName("mutedLabel")
        layout.addWidget(brand_dot)
        layout.addWidget(brand)
        layout.addSpacing(16)
        layout.addWidget(self.use_docker_cb)
        layout.addWidget(container_label)
        layout.addWidget(self.container)
        layout.addWidget(theme_label)
        layout.addWidget(self.theme_combo)
        layout.addWidget(font_label)
        layout.addWidget(self.font_scale)
        layout.addWidget(language_label)
        layout.addWidget(self.language_combo)
        layout.addStretch(1)
        layout.addWidget(self.host_ip)
        layout.addWidget(self.qt_label)

    def use_docker(self):
        return self.use_docker_cb.isChecked()

    def container_name(self):
        return self.container.text().strip()

    def font_scale_value(self):
        return FONT_SCALE_OPTIONS.get(self.font_scale.currentText(), FONT_SCALE_OPTIONS[DEFAULT_FONT_SCALE_LABEL])


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("RealGazebo 런처")
        self.resize(1560, 980)

        root = QWidget()
        layout = QVBoxLayout(root)
        layout.setContentsMargins(0, 0, 0, 0)
        self.shared = SharedSettings()
        layout.addWidget(self.shared)
        self.shared.font_scale.currentTextChanged.connect(self.apply_font_scale)
        self.shared.theme_combo.currentTextChanged.connect(self._apply_theme_selection)
        self.shared.language_combo.currentTextChanged.connect(self._apply_language_selection)

        tabs = QTabWidget()
        self.simulation_tab = SimulationTab(self.shared)
        self.ops_tab = OpsTab(self.shared)
        self.replay_tab = ReplayTab(self.shared)
        self.episode_tab = EpisodeTab(self.shared)
        self.allocation_tab = AllocationTab(self.shared, self.episode_tab, self.simulation_tab.agent_status)
        self.copilot_tab = CopilotTab(self.shared, self.ops_tab, self.allocation_tab)
        self.system_tab = SystemTab(self.shared)
        self.simulation_tab.spawnPreviewChanged.connect(self.episode_tab.set_preview_registry)
        self.simulation_tab.spawnPreviewChanged.connect(self.allocation_tab.set_preview_registry)
        self.simulation_tab.spawnPreviewChanged.connect(self.ops_tab.set_registry)
        self.simulation_tab.agent_status.statusesChanged.connect(self.episode_tab.set_agent_statuses)
        self.simulation_tab.agent_status.statusesChanged.connect(self.allocation_tab.set_agent_statuses)
        self.simulation_tab.agent_status.statusesChanged.connect(self.ops_tab.set_statuses)
        self.episode_tab.episodesChanged.connect(self.ops_tab.set_mission)
        self.allocation_tab.allocationChanged.connect(self.ops_tab.set_allocation)
        self.allocation_tab.eventLogged.connect(lambda message, severity: self.ops_tab.add_event(message, severity))
        self.allocation_tab.vehicleStatesChanged.connect(self.ops_tab.set_manual_states)
        self.ops_tab.zonesChanged.connect(self.allocation_tab.set_zones)
        self.ops_tab.zonesChanged.connect(self.episode_tab.set_zones)
        self.ops_tab.zonesChanged.connect(self.simulation_tab.preview.set_zones)
        self.allocation_tab.zonesChanged.connect(self.ops_tab.load_zones)
        self.ops_tab.vehicleFailRequested.connect(self.allocation_tab.mark_vehicle_failed)
        self.ops_tab.reallocateRequested.connect(self.allocation_tab.reallocate)
        self.ops_tab.basemapChanged.connect(self._apply_basemap)
        self.episode_tab.set_preview_registry(self.simulation_tab.preview_registry())
        self.allocation_tab.set_preview_registry(self.simulation_tab.preview_registry())
        self.ops_tab.set_registry(self.simulation_tab.preview_registry())
        tabs.addTab(self.simulation_tab, "시뮬레이션")
        tabs.addTab(self.ops_tab, "운영")
        tabs.addTab(self.replay_tab, "재생")
        tabs.addTab(self.episode_tab, "에피소드")
        tabs.addTab(self.allocation_tab, "작업 할당")
        tabs.addTab(self.copilot_tab, "코파일럿")
        tabs.addTab(self.system_tab, "시스템")
        tabs.setDocumentMode(True)
        layout.addWidget(tabs, 1)
        self.setCentralWidget(root)
        apply_button_variants(self)
        self.tabs = tabs
        for index in range(tabs.count()):
            shortcut = QShortcut(QKeySequence(f"Ctrl+{index + 1}"), self)
            shortcut.activated.connect(lambda ix=index: self.tabs.setCurrentIndex(ix))
        self._restore_config()
        translate_widget_tree(self)

    def _apply_language_selection(self, label):
        code = LANG_LABELS.get(label, "ko")
        if code == current_language():
            return
        config = load_app_config()
        config["language"] = code
        save_app_config(config)
        show_info(self, tr("언어"), tr("언어 설정은 프로그램을 다시 시작하면 적용됩니다."))

    def _restore_config(self):
        config = load_app_config()
        if not config:
            return
        try:
            theme_name = str(config.get("theme", ""))
            if theme_name in THEMES:
                for label, name in THEME_LABELS.items():
                    if name == theme_name:
                        self.shared.theme_combo.setCurrentText(label)
                        break
            scale_label = str(config.get("font_scale", ""))
            if scale_label in FONT_SCALE_OPTIONS:
                self.shared.font_scale.setCurrentText(scale_label)
            if "container" in config:
                self.shared.container.setText(str(config["container"]))
            if "use_docker" in config:
                self.shared.use_docker_cb.setChecked(bool(config["use_docker"]))
            algorithm = str(config.get("algorithm", ""))
            if algorithm in list_algorithm_names():
                self.allocation_tab.algorithm.setCurrentText(algorithm)
            if "max_tasks" in config:
                self.allocation_tab.max_tasks.setValue(int(config["max_tasks"]))
            if "energy_aware" in config:
                self.allocation_tab.energy_aware.setChecked(bool(config["energy_aware"]))
            if "restart_on_reassign" in config:
                self.allocation_tab.restart_on_reassign.setChecked(bool(config["restart_on_reassign"]))
            if "use_arrival" in config:
                self.episode_tab.use_arrival.setChecked(bool(config["use_arrival"]))
            if "arrival_timeout" in config:
                self.episode_tab.arrival_timeout.setValue(float(config["arrival_timeout"]))
            basemap = config.get("basemap")
            if isinstance(basemap, dict) and basemap.get("lat") is not None:
                QTimer.singleShot(500, lambda: self.ops_tab.load_basemap_settings(basemap))
            rules = config.get("rules")
            if isinstance(rules, dict):
                for rule_id, stored in rules.items():
                    rule = self.ops_tab.rules.get(rule_id)
                    if rule is None or not isinstance(stored, dict):
                        continue
                    rule["enabled"] = bool(stored.get("enabled", rule["enabled"]))
                    if rule.get("threshold") is not None and stored.get("threshold") is not None:
                        rule["threshold"] = float(stored["threshold"])
                    if stored.get("effect") in RULE_EFFECT_LABELS:
                        rule["effect"] = str(stored["effect"])
        except Exception:
            pass

    def closeEvent(self, event):
        save_app_config(
            {
                "language": LANG_LABELS.get(self.shared.language_combo.currentText(), "ko"),
                "theme": THEME_LABELS.get(self.shared.theme_combo.currentText(), "dark"),
                "font_scale": self.shared.font_scale.currentText(),
                "container": self.shared.container_name(),
                "use_docker": self.shared.use_docker(),
                "algorithm": self.allocation_tab.algorithm.currentText(),
                "max_tasks": int(self.allocation_tab.max_tasks.value()),
                "energy_aware": self.allocation_tab.energy_aware.isChecked(),
                "restart_on_reassign": self.allocation_tab.restart_on_reassign.isChecked(),
                "use_arrival": self.episode_tab.use_arrival.isChecked(),
                "arrival_timeout": float(self.episode_tab.arrival_timeout.value()),
                "rules": self.ops_tab.rules,
                "basemap": self.ops_tab.basemap_settings,
            }
        )
        try:
            self.ops_tab.recorder.stop()
            self.simulation_tab.agent_status.stop_monitor()
        except Exception:
            pass
        super().closeEvent(event)

    def _apply_basemap(self, payload):
        for preview in (
            self.simulation_tab.preview,
            self.ops_tab.map,
            self.replay_tab.map,
            self.episode_tab.preview,
            self.allocation_tab.preview,
        ):
            preview.set_base_map(payload)

    def _apply_theme_selection(self, label):
        app = QApplication.instance()
        if app is None:
            return
        apply_theme(app, self.shared.font_scale_value(), THEME_LABELS.get(label, "dark"))
        self.ops_tab.refresh_theme()
        self.replay_tab.refresh_theme()
        self.update()

    def apply_font_scale(self):
        app = QApplication.instance()
        if app is None:
            return
        apply_dark_theme(app, self.shared.font_scale_value())
        scale = self.shared.font_scale_value()
        for log in self.findChildren(CommandLog):
            log.refresh_font()
        for text in self.findChildren(QPlainTextEdit):
            text.setFont(mono_font())
        for label in self.findChildren(QLabel):
            if label.objectName() == "pageTitle":
                font = label.font()
                font.setPixelSize(max(18, int(15 * scale)))
                label.setFont(font)
        for button in self.findChildren(QPushButton):
            if button.objectName() == "helpButton":
                size = max(30, int(16 * scale))
                button.setFixedSize(size, size)
        self.resize_for_font_scale()

    def resize_for_font_scale(self):
        scale = self.shared.font_scale_value()
        self.resize(max(1560, int(1120 * scale)), max(980, int(620 * scale)))


def _apply_dark_palette(app):
    """Palette backstop so widgets the QSS does not match (menus, file
    dialogs, native popups) still render dark instead of light-on-light."""
    t = THEME
    palette = QPalette()

    def role(name):
        return qt_attr(QPalette, "ColorRole", name)

    palette.setColor(role("Window"), QColor(t["card"]))
    palette.setColor(role("WindowText"), QColor(t["text"]))
    palette.setColor(role("Base"), QColor(t["input"]))
    palette.setColor(role("AlternateBase"), QColor(t["card"]))
    palette.setColor(role("Text"), QColor(t["text"]))
    palette.setColor(role("Button"), QColor(t["input"]))
    palette.setColor(role("ButtonText"), QColor(t["text"]))
    palette.setColor(role("ToolTipBase"), QColor(t["input"]))
    palette.setColor(role("ToolTipText"), QColor(t["text"]))
    palette.setColor(role("Highlight"), QColor(t["blue"]))
    palette.setColor(role("HighlightedText"), QColor("#ffffff"))
    try:
        palette.setColor(role("PlaceholderText"), QColor(t["text2"]))
    except AttributeError:
        pass
    app.setPalette(palette)


def apply_theme(app, font_scale=None, theme_name=None):
    if theme_name is not None:
        set_theme(theme_name)
    scale = float(font_scale if font_scale is not None else app_font_scale())
    app.setProperty("font_scale", scale)
    app.setProperty("theme_name", current_theme_name())
    t = THEME

    def px(value, minimum=1):
        return max(minimum, int(round(value * scale)))

    _apply_dark_palette(app)
    app.setStyleSheet(
        f"""
        QMainWindow, QDialog, QMessageBox {{
            background: {t['bg']};
        }}
        QWidget {{
            color: {t['text']};
            font-family: "Pretendard", "Noto Sans KR", "Noto Sans CJK KR", "Malgun Gothic", "Inter", "Segoe UI", sans-serif;
            font-size: {px(12)}px;
        }}
        QLabel {{
            background: transparent;
        }}
        QWidget#topBar {{
            background: {t['card']};
            border-bottom: 1px solid {t['line']};
        }}
        QLabel#brandDot {{
            color: {t['blue']};
            font-size: {px(13)}px;
            font-weight: 800;
        }}
        QLabel#brandLabel {{
            color: {t['text']};
            font-size: {px(13.5)}px;
            font-weight: 800;
        }}
        QLabel#pageTitle {{
            color: {t['text']};
        }}
        QLabel#panelTitle {{
            color: {t['text2']};
            font-weight: 700;
        }}
        QLabel#mutedLabel {{
            color: {t['text2']};
        }}
        QPushButton#helpButton {{
            background: {t['input']};
            color: {t['text2']};
            border: none;
            border-radius: {px(8)}px;
            font-weight: 700;
            padding: 0px;
        }}
        QPushButton#helpButton:hover {{
            background: {t['hover']};
            color: {t['text']};
        }}
        QTabWidget::pane {{
            border: none;
            background: transparent;
        }}
        QTabBar {{
            background: transparent;
            qproperty-drawBase: 0;
        }}
        QTabBar::tab {{
            background: transparent;
            color: {t['text2']};
            border: none;
            border-radius: {px(9)}px;
            padding: {px(7)}px {px(14)}px;
            margin: {px(8)}px {px(3)}px;
            font-weight: 600;
        }}
        QTabBar::tab:selected {{
            background: {t['input']};
            color: {t['text']};
        }}
        QTabBar::tab:hover:!selected {{
            color: {t['text']};
        }}
        QGroupBox {{
            background: {t['card']};
            border: none;
            border-radius: 14px;
            margin-top: {px(20)}px;
            padding: {px(9)}px;
        }}
        QGroupBox::title {{
            subcontrol-origin: margin;
            subcontrol-position: top left;
            left: {px(2)}px;
            top: 0px;
            color: {t['text2']};
            font-weight: 700;
        }}
        QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {{
            background: {t['input']};
            color: {t['text']};
            border: 1px solid transparent;
            border-radius: {px(7)}px;
            padding: {px(4)}px {px(7)}px;
            selection-background-color: {t['blue']};
            selection-color: #ffffff;
        }}
        QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{
            border: 1px solid {t['blue']};
        }}
        QComboBox::drop-down {{
            border: none;
            width: {px(18)}px;
        }}
        QComboBox QAbstractItemView {{
            background: {t['input']};
            color: {t['text']};
            border: 1px solid {t['line']};
            border-radius: {px(7)}px;
            selection-background-color: {t['blue']};
            selection-color: #ffffff;
            outline: none;
        }}
        QSpinBox::up-button, QSpinBox::down-button,
        QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {{
            background: transparent;
            border: none;
            width: {px(13)}px;
        }}
        QTextEdit, QPlainTextEdit {{
            background: {t['card']};
            color: {t['text']};
            border: 1px solid {t['line']};
            border-radius: {px(9)}px;
            padding: {px(4)}px;
            selection-background-color: {t['blue']};
            selection-color: #ffffff;
        }}
        QTableWidget {{
            background: {t['card']};
            color: {t['text']};
            border: none;
            border-radius: {px(9)}px;
            gridline-color: {t['line']};
            selection-background-color: rgba(49, 130, 246, 0.28);
            selection-color: {t['text']};
        }}
        QTableWidget::item {{
            padding: {px(4)}px;
            border: none;
            border-bottom: 1px solid {t['grid']};
        }}
        QHeaderView::section {{
            background: {t['card']};
            color: {t['text2']};
            border: none;
            border-bottom: 1px solid {t['line']};
            padding: {px(5)}px;
            font-weight: 600;
        }}
        QTableCornerButton::section {{
            background: {t['card']};
            border: none;
        }}
        QPushButton {{
            background: {t['input']};
            color: {t['text']};
            border: none;
            border-radius: {px(8)}px;
            padding: {px(6)}px {px(12)}px;
            font-weight: 600;
        }}
        QPushButton:hover {{
            background: {t['hover']};
        }}
        QPushButton:pressed {{
            background: {t['pressed']};
        }}
        QPushButton:disabled {{
            color: {t['text3']};
        }}
        QPushButton[variant="primary"] {{
            background: {t['blue']};
            color: #ffffff;
            font-weight: 700;
        }}
        QPushButton[variant="primary"]:hover {{
            background: {t['blue_hover']};
        }}
        QPushButton[variant="primary"]:pressed {{
            background: {t['blue_press']};
        }}
        QPushButton[variant="tonal"] {{
            background: rgba(49, 130, 246, 0.16);
            color: {t['blue_soft']};
        }}
        QPushButton[variant="tonal"]:hover {{
            background: rgba(49, 130, 246, 0.28);
        }}
        QPushButton[variant="danger"] {{
            background: rgba(240, 68, 82, 0.15);
            color: {t['red']};
        }}
        QPushButton[variant="danger"]:hover {{
            background: rgba(240, 68, 82, 0.26);
        }}
        QCheckBox {{
            background: transparent;
            spacing: {px(6)}px;
        }}
        QCheckBox::indicator {{
            width: {px(13)}px;
            height: {px(13)}px;
            border: 1px solid {t['text3']};
            border-radius: {px(4)}px;
            background: {t['input']};
        }}
        QCheckBox::indicator:checked {{
            background: {t['blue']};
            border: 1px solid {t['blue']};
        }}
        QSplitter::handle {{
            background: transparent;
        }}
        QScrollBar:vertical {{
            background: transparent;
            width: {px(7)}px;
            margin: 2px;
        }}
        QScrollBar::handle:vertical {{
            background: {t['hover']};
            border-radius: {px(3)}px;
            min-height: {px(18)}px;
        }}
        QScrollBar::handle:vertical:hover {{
            background: {t['text3']};
        }}
        QScrollBar:horizontal {{
            background: transparent;
            height: {px(7)}px;
            margin: 2px;
        }}
        QScrollBar::handle:horizontal {{
            background: {t['hover']};
            border-radius: {px(3)}px;
            min-width: {px(18)}px;
        }}
        QScrollBar::add-line, QScrollBar::sub-line {{
            width: 0px;
            height: 0px;
        }}
        QScrollBar::add-page, QScrollBar::sub-page {{
            background: transparent;
        }}
        QToolTip {{
            background: {t['input']};
            color: {t['text']};
            border: 1px solid {t['line']};
            border-radius: {px(5)}px;
            padding: {px(4)}px;
        }}
        QMenu {{
            background: {t['card']};
            color: {t['text']};
            border: 1px solid {t['line']};
            border-radius: {px(7)}px;
            padding: {px(4)}px;
        }}
        QMenu::item {{
            background: transparent;
            padding: {px(5)}px {px(14)}px;
            border-radius: {px(5)}px;
        }}
        QMenu::item:selected {{
            background: {t['blue']};
            color: #ffffff;
        }}
        QMenu::item:disabled {{
            color: {t['text3']};
        }}
        QMenu::separator {{
            height: 1px;
            background: {t['line']};
            margin: {px(4)}px {px(6)}px;
        }}
        QListView, QTreeView {{
            background: {t['input']};
            color: {t['text']};
            border: none;
            border-radius: {px(6)}px;
            selection-background-color: {t['blue']};
            selection-color: #ffffff;
        }}
        QListView::item:selected, QTreeView::item:selected {{
            background: {t['blue']};
            color: #ffffff;
        }}
        QToolButton {{
            background: {t['input']};
            color: {t['text']};
            border: none;
            border-radius: {px(6)}px;
            padding: {px(3)}px;
        }}
        QToolButton:hover {{
            background: {t['hover']};
        }}
        """
    )


def apply_dark_theme(app, font_scale=None):
    """Backward-compatible alias: applies the CURRENT theme (tests, doc tools)."""
    apply_theme(app, font_scale)


def main():
    app = QApplication(sys.argv)
    startup_config = load_app_config()
    set_language(str(startup_config.get("language", "ko")))
    retranslate_label_maps()
    apply_dark_theme(app, FONT_SCALE_OPTIONS[DEFAULT_FONT_SCALE_LABEL])
    window = MainWindow()
    window.resize_for_font_scale()
    window.show()
    if hasattr(app, "exec"):
        return app.exec()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
