# RealGazebo PyQt GUI

RealGazebo-ROS2를 위한 PyQt 기반 시뮬레이션 GUI입니다. 차량 배치, 에피소드 작성, 분산 작업 할당, 실시간 에이전트 상태 확인을 한 화면에서 수행할 수 있습니다.

![운영(COP) 탭 — 라이브 맵, 함대 상태, 알림 피드, 미션 타임라인](docs/images/tab-ops-cop.png)

이 저장소의 GUI는 **독립적인 시뮬레이터가 아닙니다.** 이미 설치되고 빌드된 RealGazebo-ROS2/PX4 환경 위에 추가하는 확장 프로그램입니다. GUI 파일만 별도 GitHub 저장소에 올리는 경우에도, 실제 실행할 때는 호환되는 RealGazebo-ROS2 작업공간의 같은 경로에 배치해야 합니다.

## 목차

- [주요 기능](#주요-기능)
- [실행 환경](#실행-환경)
- [설치 방법](#설치-방법)
- [실행 방법](#실행-방법)
- [기본 사용 순서](#기본-사용-순서)
- [상단 공통 설정](#상단-공통-설정) — 테마 · 글자 크기 · 언어
- [시뮬레이션 탭](#시뮬레이션-탭) — 스폰 배치와 시뮬레이터 실행
- [운영 탭 (COP)](#운영-탭-cop) — 실시간 감시 · 존 · 실제 지도 · 룰 · 기록
- [재생 탭](#재생-탭) — 기록 리플레이
- [에피소드 탭](#에피소드-탭) — waypoint · 패턴 · 팀 플레이
- [작업 할당 탭](#작업-할당-탭) — 알고리즘 4종 · 재할당 COA
- [코파일럿 탭](#코파일럿-탭) / [시스템 탭](#시스템-탭)
- [파일 구조](#파일-구조)
- [GitHub 업로드 안내](#github-업로드-안내)
- [트러블슈팅](#트러블슈팅)

## 주요 기능

- PyQt6 기반 한국어 인터페이스, 토스 스타일 다크 테마, `1x`~`2.5x` 전역 글자 크기
- 7개 탭: 시뮬레이션 · 운영(COP) · 재생 · 에피소드 · 작업 할당 · 코파일럿 · 시스템
- 단일/혼합 차량 스폰 YAML 생성, 스폰 위치 지도 미리보기·드래그·상세 편집, 카나리 스폰(1대 선검증)
- 운영 탭 공통작전상황도: 실시간 위치·이동 궤적·계획 경로·할당 라인·함대 상태 카드·알림 피드를 한 지도에
- 지오펜스 존(금지/운용구역) 그리기, 실시간 침범 알림, 사전 검사 연동, 시나리오 저장
- 모든 지도에서 휠 줌 · 우클릭 드래그 이동 · 휠클릭 화면 맞춤
- 미션 레코더(JSONL) + 재생 탭: 타임라인 슬라이더·배속·이벤트 시킹으로 사후 분석
- 할당 알고리즘 4종: auction(그리디) · **cbba(삽입 기반, 권장)** · hungarian(라운드 최적 기준선) · murdtap(분산 ADMM)
- 모든 할당 결과에 헝가리안 기준선 대비 갭 표시, MURDTAP 수렴 스파크라인
- 에너지 인지 할당(누적 배터리 예산·귀환 여유), 작업 시간창(cbba 일정 반영), 도메인 매칭(공중/지상/수상)
- 재할당 시 다중 대응안(COA): 전역 재할당/국소 수리/저순위 축소를 지표 비교 후 선택
- 자동화 룰 엔진: 저배터리/신호 손실/존 침범 → 알림·실패 표시·재할당 자동 발동
- 텔레메트리 워치독(ok→지연→손실), 미션 타임라인(Gantt), 팀 플레이(영역 수색·경계 순찰·동시 도착)
- 에피소드 도착 판정(수용 반경 기반, 도착 후 유지·타임아웃 폴백)
- Claude 기반 코파일럿 탭(읽기 전용 임무 자문, ANTHROPIC_API_KEY 필요)
- 헤드리스 알고리즘 벤치마크 CLI와 회귀 테스트 스위트, 스택 점검(하트비트 프로브)
- 사용자 설정 영속화(`~/.config/realgazebo_gui.json`), Ctrl+1~7 탭 전환

각 기능의 스크린샷은 아래 해당 절에 함께 실려 있으며, 전체 원본은 [docs/images/](docs/images/)에 있습니다.
GUI를 변경한 뒤에는 `python3 scripts/docs_screenshots.py`로 전체 스크린샷을 다시 생성할 수 있습니다(디스플레이 불필요, 데모 데이터 자동 주입).

## 실행 환경

### 권장 환경

- Windows 11
- WSL2 Ubuntu 22.04
- WSLg 또는 X11 화면 출력 환경
- Docker Desktop의 WSL integration 또는 Ubuntu 내부 Docker Engine
- Python 3.10 이상
- RealGazebo-ROS2 호환 작업공간
- PX4 SITL 및 `px4_msgs`
- Docker 이미지 `aware4docker/realgazebo:1.1`

현재 기본 설정은 다음 경로와 이름을 사용합니다.

| 항목 | 기본값 |
|---|---|
| Docker 컨테이너 | `realgazebo` |
| 컨테이너 내부 RealGazebo | `/home/user/realgazebo/RealGazebo-ROS2` |
| 컨테이너 내부 PX4 | `/home/user/realgazebo/RealGazebo-PX4` |
| ROS 2 | Jazzy |
| Docker 이미지 | `aware4docker/realgazebo:1.1` |
| 지원 월드 | `c-track`, `urban`, `vils` |
| 지원 차량 | `x500`, `rover_ackermann`, `lc_62`, `boat` |

경로 또는 Docker 이미지가 다른 환경에서는 [backend.py](scripts/realgazebo_gui/backend.py)의 설정과 `scripts/run_realgazebo.sh`를 환경에 맞게 수정해야 합니다.

## 설치 방법

### 1. RealGazebo 기반 환경 준비

GUI만 별도 저장소로 배포하더라도 실제 실행 디렉터리에는 원본 RealGazebo-ROS2가 있어야 합니다.

예시 작업공간:

```text
/home/<user>/RealGazebo-ROS2/
├── src/
├── install/
├── scripts/
└── README.md
```

원본 프로젝트가 Git submodule을 사용한다면 먼저 초기화합니다.

```bash
cd /home/<user>/RealGazebo-ROS2
git submodule update --init --recursive
```

Docker 이미지를 사용한다면 한 번 받아 둡니다.

```bash
docker pull aware4docker/realgazebo:1.1
```

이미지와 Python 패키지가 준비된 이후에는 대부분의 GUI 실행과 시뮬레이션을 오프라인에서도 사용할 수 있습니다.

### 2. GUI 파일 배치

GUI 저장소의 파일을 RealGazebo-ROS2 루트에 **디렉터리 구조를 유지한 상태로** 배치합니다.

최종적으로 다음 파일이 보여야 합니다.

```text
RealGazebo-ROS2/
├── README.md
└── scripts/
    ├── gui_launcher.py
    ├── requirements-gui.txt
    ├── run_realgazebo.sh
    ├── realgazebo_gui/
    ├── episode_manifest.py
    ├── episode_patterns.py
    ├── episode_runner.py
    ├── task_algorithms/
    ├── task_costs.py
    ├── task_models.py
    └── task_to_episode.py
```

### 3. GUI Python 패키지 설치

WSL Ubuntu 터미널에서 실행합니다.

```bash
cd /home/<user>/RealGazebo-ROS2
python3 -m pip install --user -r scripts/requirements-gui.txt
```

설치되는 주요 패키지는 다음과 같습니다.

- `PyQt6`: GUI
- `PyYAML`: 스폰 YAML 읽기/쓰기
- `numpy`: MURDTAP 작업 할당 알고리즘
- `scipy`: 헝가리안 최적 기준선 알고리즘
- `anthropic` (선택): 코파일럿 탭. `python3 -m pip install --user anthropic` 후
  `ANTHROPIC_API_KEY` 환경 변수를 설정해야 동작합니다.

`rclpy`와 `px4_msgs`는 일반 pip 패키지가 아니라 ROS 2 작업공간 또는 Docker 이미지에서 제공되어야 합니다.

### 4. 화면 출력 확인

WSLg 환경에서는 일반적으로 별도 설정 없이 PyQt 창이 표시됩니다.

```bash
echo "$DISPLAY"
```

값이 비어 있거나 창이 나타나지 않으면 WSLg/X server 구성을 먼저 확인합니다. Gazebo GUI를 Docker에서 표시할 때는 `xhost` 명령과 `/tmp/.X11-unix` 공유도 필요합니다. 현재 `run_realgazebo.sh`가 이 설정을 사용합니다.

## 실행 방법

### WSL Ubuntu 터미널에서 실행

```bash
cd /home/<user>/RealGazebo-ROS2
python3 scripts/gui_launcher.py
```

패키지 방식으로도 실행할 수 있습니다.

```bash
cd /home/<user>/RealGazebo-ROS2/scripts
python3 -m realgazebo_gui
```

### Windows PowerShell에서 실행

PowerShell에서 `/home/...` 경로로 직접 `cd`하면 Windows 경로로 해석되어 실패합니다. WSL 명령을 통해 실행합니다.

```powershell
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/<user>/RealGazebo-ROS2 && python3 scripts/gui_launcher.py"
```

패키지 설치도 같은 방식으로 할 수 있습니다.

```powershell
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/<user>/RealGazebo-ROS2 && python3 -m pip install --user -r scripts/requirements-gui.txt"
```

## 기본 사용 순서

권장 흐름은 다음과 같습니다.

1. `시뮬레이션` 탭에서 차량 종류, 수량, 스폰 위치를 설정합니다.
2. `미리보기 새로고침`으로 배치를 확인합니다.
3. `시뮬레이션 시작`으로 Docker/Gazebo/PX4를 실행합니다.
4. 에이전트 상태 표에서 배터리와 실시간 위치가 들어오는지 확인합니다.
5. `에피소드` 탭에서 직접 waypoint를 만들거나 패턴을 생성합니다.
6. 분산 할당 실험은 `작업 할당` 탭에서 작업을 만들고 알고리즘을 실행합니다.
7. 실행 중 차량 실패 또는 저배터리 상태가 생기면 상태 동기화 후 재할당합니다.

각 탭 상단의 `?` 버튼을 누르면 해당 탭의 상세 도움말을 볼 수 있습니다.

![탭별 상세 도움말 다이얼로그](docs/images/dialog-help.png)

## 상단 공통 설정

- `Docker 사용`: 체크하면 ROS/에피소드/상태 모니터 명령을 Docker 컨테이너 안에서 실행합니다.
- `컨테이너`: 기본값은 `realgazebo`입니다.
- `테마`: 다크/라이트 모드를 즉시 전환합니다.
- `글자 크기`: `1x`부터 `2.5x`까지 즉시 변경할 수 있습니다. 기본값은 `2x`입니다.
- `언어`: 한국어/English/日本語/中文. 변경 후 프로그램을 다시 시작하면 적용됩니다
  (탭·버튼·상태 등 주요 UI가 번역되며, 도움말 본문과 일부 로그는 한국어로 유지됩니다).
- `호스트 IP`: WSL에서 감지한 기본 gateway 주소를 표시합니다.
- 위 설정은 `~/.config/realgazebo_gui.json`에 저장되어 다음 실행에도 유지됩니다.

라이트 모드:

![라이트 모드 — 운영 탭](docs/images/theme-light-ops.png)

언어 설정 (영어 UI 예시):

![영어 UI](docs/images/lang-english.png)

## 시뮬레이션 탭

![시뮬레이션 탭 — 단일 스폰 배치](docs/images/tab-simulation-single.png)

### YAML 자동 생성

`YAML 자동 생성`을 켜면 화면의 차량 배치 설정을 이용해 `/tmp/realgazebo_gui.yaml` 또는 `/tmp/realgazebo_gui_mixed.yaml`을 생성합니다.

끄면 기존 RealGazebo YAML 파일을 선택하여 사용합니다.

### 배치 모드

- `single`: 같은 종류의 차량을 X/Y 간격으로 반복 배치합니다.
- `mixed`: 차량 종류별 수량, lane X, 기준 Y, Y 간격을 지정합니다.
- `3종 혼합 프리셋`: x500, rover_ackermann, lc_62를 각각 한 대씩 배치합니다.

혼합 배치 모드:

![시뮬레이션 탭 — 혼합 스폰 배치](docs/images/tab-simulation-mixed.png)

미리보기에서 스폰 점을 드래그하면 X/Y가 바뀝니다. 점을 더블클릭하면 차량 종류, X/Y/Z/Yaw를 직접 수정할 수 있습니다.

![스폰 위치 상세 편집 다이얼로그](docs/images/dialog-spawn-edit.png)

`미리보기 새로고침`을 누르면 같은 차량 분포가 에피소드 탭과 작업 할당 탭에도 전달됩니다.

### 실행 옵션

- `PX4 경로`: 컨테이너 안의 PX4-Autopilot 경로
- `월드`: `c-track`, `urban`, `vils`
- `언리얼 IP`: Unreal UDP 연동 대상 IP
- `GPU`: NVIDIA Docker GPU 옵션 사용
- `Gazebo GUI 표시`: headless 대신 Gazebo 창 표시

### 실시간 에이전트 상태

상태 모니터는 차량별로 다음 ROS 2 토픽을 구독합니다.

```text
/vehicleN/fmu/out/battery_status
/vehicleN/fmu/out/vehicle_status_v1
/vehicleN/fmu/out/vehicle_local_position
```

표시 항목:

- 차량 번호와 타입
- 정상, 저배터리, 실패, 제외, 신호 없음 상태
- 배터리 잔량
- PX4 nav state
- 월드 기준 X/Y/Z
- 마지막 메시지 수신 시간

`A1`, `A2`와 같은 현재 위치 마커는 토픽이 수신될 때마다 지도에서 움직입니다. 각 차량은 고정된 개별 색상을 사용하며, 이후 waypoint와 작업 경로도 같은 색을 사용합니다.

시뮬레이션 시작 후 약 7초 뒤 상태 모니터가 자동 시작됩니다. 자동 시작이 실패하면 컨테이너가 실행된 뒤 `상태 모니터 시작`을 직접 누릅니다.

## 운영 탭 (COP)

시뮬레이션이 도는 동안 함대 전체를 한 화면에서 감시하는 공통작전상황도입니다.

![운영 탭 — 지도, 함대 상태 카드, 알림 피드, 타임라인](docs/images/tab-ops-cop.png)

- 지도: 실시간 위치(펄스 마커), 이동 궤적, 계획 경로(점선), 현재 할당 라인(실선), 존
- 함대 상태 카드: 배터리 바, 상태 필, 실시간 좌표 (카드 클릭 시 지도에서 강조)
- 알림 피드: 저배터리·신호 손실·존 침범·재할당 등 이벤트가 심각도 색상으로 누적
- `실제 지도`: 위도/경도(기본값: 광주과학기술원)를 지정하면 **실제 위성/도로 지도 위에서** 시뮬레이션이 표시됩니다.
  무료 타일(위성 Esri · 도로 OSM, API 키 불필요)을 내려받아 `~/.cache/realgazebo_tiles/`에 캐시하며,
  네트워크 없이 쓰려면 지도 캡처 이미지 + 중심 좌표 + 실제 가로폭(m)으로 오프라인 보정도 가능합니다.
  월드 원점(0,0)이 지정 좌표에 고정되어 드론 위치·궤적·존·작업이 모두 실제 지리 위에 정합됩니다.

  ![실제 위성 지도(광주과학기술원) 위 시뮬레이션](docs/images/feature-basemap.png)

- `존 편집`: 다각형(클릭+더블클릭) 또는 원형(중심→반지름 두 번 클릭)으로 금지구역/운용구역 생성

  ![지오펜스 존 편집 — 다각형 초안 작성 중](docs/images/feature-zone-editing.png)
- `존 관리`: 존별 이름, 종류, 고도 제한(최소~최대 m), 활성/비활성, 삭제를 한 곳에서 편집

  ![존 관리 다이얼로그](docs/images/dialog-zone-manager.png)
- 존은 고도 인지형입니다 — 상한 30m 금지구역 위(40m)를 지나는 기체는 침범으로 치지 않습니다
- 금지구역 `접근 경고`(기본 5m 이내, 룰 설정에서 조정)가 침범 전에 미리 발생합니다
- `기록 시작`: 텔레메트리·이벤트·할당 결정을 `/tmp/realgazebo_runs/run_*.jsonl`로 저장
- `룰 설정`: 조건별 임계값과 효과(알림만 / 실패 표시 / 실패 표시 후 재할당) 설정

  ![자동화 룰 설정 다이얼로그](docs/images/dialog-rules.png)
- 상단 `테마`에서 다크/라이트 모드를 전환할 수 있으며 설정은 유지됩니다

## 재생 탭

운영 탭에서 기록한 런을 다시 재생하며 사후 분석합니다.
`기록 열기` → 슬라이더/재생/배속으로 지도 상태를 시간축 탐색, 이벤트 더블클릭으로 해당 시각 이동,
런 요약(총 시간·차량별 이동 거리·알림 수)을 표시합니다.

![재생 탭 — 기록 리플레이와 이벤트 시킹](docs/images/tab-replay.png)

## 에피소드 탭

에피소드는 차량별 명령 단계를 시간 순서대로 묶은 실행 계획입니다.

![에피소드 탭 — 팀 플레이(영역 수색) 생성 결과](docs/images/tab-episode-teamplay.png)

### 지도에서 waypoint 작성

1. 차량 번호와 기본 Z/Yaw/유지 시간을 설정합니다.
2. `웨이포인트 편집`을 켭니다.
3. 지도 빈 공간을 더블클릭하여 waypoint를 추가합니다.
4. waypoint를 드래그하여 X/Y 위치를 수정합니다.
5. 세부값은 테이블 행을 선택하고 입력 폼에서 수정합니다.

`스폰 위치 사용`은 선택 차량의 초기 위치를 X/Y/Yaw 입력값으로 가져옵니다.

### 단계 모드

- `position`: x500, lc_62, boat와 같은 위치 제어 차량
- `rover_direct`: rover_ackermann의 속도/조향 직접 제어

`position`의 X/Y는 월드 좌표이고 Z는 위쪽이 양수인 고도입니다. 실행 시 `episode_runner.py`가 PX4 local NED 좌표로 변환합니다.

### 자동 패턴

- `hover`
- `circle`
- `line`
- `rectangle`
- `figure_8`
- `forward_backward`

패턴은 기존 단계 뒤에 추가하거나 선택 차량의 단계를 교체할 수 있습니다.

### 저장과 실행

- `JSON 가져오기`: 기존 에피소드 불러오기
- `JSON 내보내기`: 현재 에피소드 저장
- `에피소드 실행`: `/tmp/episode.json`을 만들고 `episode_runner.py` 실행
- `에피소드 중지`: 실행 중인 runner 종료
- `자동 종료`: 모든 차량 단계 완료 후 runner 종료

## 작업 할당 탭

![작업 할당 탭 — MURDTAP 수렴 스파크라인과 기준선 갭](docs/images/tab-allocation-murdtap.png)

### 작업 작성

작업에는 다음 정보가 포함됩니다.

- 작업 ID
- X/Y/Z 목표 위치
- 목표 위치 유지 시간
- 우선순위
- 필요한 차량 타입
- 대기, 배정, 진행, 완료, 실패 상태

`맵 편집`을 켜면 빈 공간 더블클릭으로 작업을 추가하고, 작업 점을 드래그하여 X/Y를 수정할 수 있습니다. 테이블 행을 선택하면 왼쪽 폼에 값이 로드됩니다.

### 차량 상태

- `상태 동기화`: 시뮬레이션 탭의 실시간 상태 반영
- `정상`: 할당 후보에 포함
- `실패`: 할당 후보에서 제외
- `제외`: 사용자가 명시적으로 후보에서 제외
- 저배터리/신호 없음: 자동으로 새 할당 후보에서 제외

저배터리 기준은 기본 25%입니다.

### 할당 알고리즘

- `auction`: 빠른 그리디 기준선 (경로 꼬리에 추가)
- `cbba`: 최적 위치 삽입 방식(sequential greedy = CBBA 수렴해). 대부분의 경우 총거리가 가장 짧고 시간창을 지원합니다. **권장**
- `hungarian`: scipy 기반 라운드 최적 기준선. 모든 할당 결과에 "기준선 대비 ±N%" 갭이 표시됩니다
- `murdtap`: NumPy 기반 반복 분산(ADMM) 알고리즘. 실행 시 수렴 스파크라인이 표시됩니다

`차량당 최대 작업`이 0이면 개수 제한이 없습니다. `옵션 JSON`에서 알고리즘별 세부 설정을 바꿀 수 있습니다.

- `존 제약 적용`(기본 켜짐): 활성 금지구역 안(또는 운용구역 밖)의 작업을 배정에서 제외하고 결과에 표시합니다. 사전 검사는 경로가 금지구역을 **통과**하는 경우도 경고합니다
- `에너지 인지 할당`: 배터리로 왕복 불가능한 작업을 후보에서 제외합니다(경로 누적 소모 반영, 예비 20%)
- 작업의 `시작 가능(s)/마감(s)` 시간창은 cbba가 차종 속도 기반 일정으로 반영합니다
- `필요 기체`에 `공중`/`지상`/`수상`을 넣으면 도메인 단위로 후보를 제한합니다
- `재할당`은 전역 재할당/국소 수리/저순위 축소 3가지 대응안(COA)을 지표와 함께 제시합니다

  ![재할당 대응안(COA) 비교 선택 다이얼로그](docs/images/dialog-coa.png)

알고리즘 비교는 GUI 없이도 가능합니다:

```bash
python3 scripts/benchmark_allocation.py --vehicles 3,5 --tasks 8,15 --instances 5
```

### 결과와 사전 검사

할당 결과에는 다음 정보가 표시됩니다.

- 점수와 실행 시간
- 배정/미배정 작업 수
- 총 예상 이동 거리
- 예상 전체 완료 시간
- 차량별 작업 부하 편차
- 차량별 작업 순서

`사전 검사`는 중복 ID, 잘못된 Z/유지 시간, 너무 가까운 작업, 시간대가 겹치는 근접 경로를 확인합니다.

### 동적 재할당

1. 완료된 작업을 `완료`로 표시합니다.
2. 실패 차량을 선택하고 `실패`로 표시하거나 상태 동기화를 실행합니다.
3. `재할당`을 누릅니다.
4. 완료되지 않은 작업만 활성 차량에 다시 배정됩니다.
5. `재할당 후 실행`이 켜져 있으면 기존 episode runner를 중지하고 새 계획을 실행합니다.

활성 차량에 실시간 위치가 있으면 그 위치를 재할당 비용 계산의 시작점으로 사용합니다.

### 시나리오 저장

시나리오 JSON에는 다음 항목이 저장됩니다.

- 차량 registry와 초기 위치
- 작업 목록과 상태
- 차량 상태
- 선택 알고리즘
- 최대 작업 수
- 알고리즘 옵션 JSON

동일한 조건에서 알고리즘을 비교할 때 사용합니다.

## 코파일럿 탭

현재 임무 스냅샷(차량 상태·작업·할당·존·최근 알림)을 컨텍스트로 Claude에게 질문하는
읽기 전용 자문 패널입니다. `anthropic` 패키지 설치와 `ANTHROPIC_API_KEY` 환경 변수가 필요하며,
미설정 시 화면 하단에 안내가 표시됩니다.

![코파일럿 탭](docs/images/tab-copilot.png)

## 시스템 탭

![시스템 탭 — 스택 점검, 벤치마크, 테스트 실행](docs/images/tab-system.png)

- `컨테이너 목록`: `docker ps`
- `컨테이너 로그`: 선택 컨테이너의 `docker logs -f`
- `submodule 상태`: `git submodule status`
- `스택 점검`: 컨테이너 상태 → fmu 토픽 수 → 차량별 PX4 하트비트를 한 번에 점검
- `알고리즘 벤치마크`: 무작위 시나리오로 4개 알고리즘 비교 (CSV 출력)
- `테스트 실행`: `scripts/tests/`의 회귀 테스트 전체 실행

시뮬레이션 시작 실패 시 컨테이너 목록, 컨테이너 로그, GUI 로그 순서로 확인하는 것이 좋습니다.

## 파일 구조

```text
docs/
└── images/                          # 이 문서에 실린 설명서 스크린샷 18장
scripts/
├── gui_launcher.py                 # 기존 실행 명령을 유지하는 wrapper
├── requirements-gui.txt            # PyQt/PyYAML/NumPy/SciPy 의존성
├── run_realgazebo.sh               # Docker/Gazebo/PX4 실행 연동
├── benchmark_allocation.py         # 헤드리스 알고리즘 벤치마크 CLI
├── docs_screenshots.py             # 설명서 스크린샷 자동 생성 (오프스크린)
├── episode_manifest.py             # 최신 스폰 registry 저장/불러오기
├── episode_patterns.py             # 경로 패턴 + 팀 플레이(수색/순찰/동시 도착) 생성
├── episode_runner.py               # ROS 2/PX4 에피소드 실행기 (도착 판정 포함)
├── rover_direct_control.py         # rover 속도/조향 직접 제어 (GUI가 사용)
├── task_costs.py                    # 비용/에너지/일정(시간창)/도메인 계산
├── task_models.py                   # 작업(시간창 포함)/차량/결과 데이터 모델
├── task_to_episode.py               # 할당 결과를 에피소드로 변환
├── task_algorithms/
│   ├── __init__.py
│   ├── base.py
│   ├── registry.py
│   ├── auction.py                   # 그리디 기준선 (다중 패스)
│   ├── cbba.py                      # 삽입 기반 번들 할당 (권장)
│   ├── hungarian.py                 # scipy 라운드 최적 기준선
│   └── murdtap.py                   # 분산 ADMM (+residual 계측, adaptive rho)
├── tests/
│   ├── run_tests.py                 # 회귀 테스트 러너 (36개)
│   ├── test_allocation.py
│   ├── test_patterns.py
│   ├── test_scenario_store.py
│   ├── test_zones.py                # 존 기하/고도/교차 판정
│   ├── test_geo.py                  # 실제 지도 좌표/타일 변환
│   └── test_gui_smoke.py            # 오프스크린 GUI 스모크
└── realgazebo_gui/
    ├── __init__.py
    ├── __main__.py
    ├── app.py                       # PyQt 화면과 7개 탭 전체
    ├── backend.py                   # YAML, Docker, ROS 명령, JSON, 스택 점검
    ├── i18n.py                      # 언어 설정 (한국어/English/日本語/中文)
    ├── README.md                    # 패키지 내부 구조 요약
    └── support/
        ├── __init__.py
        ├── agent_status_monitor.py  # 배터리/상태/위치 ROS 구독 + 링크 워치독
        ├── mission_checks.py        # 사전 검사와 지표 계산
        ├── scenario_store.py        # 시나리오 저장/불러오기 (존·시간창 포함)
        ├── zones.py                 # 지오펜스 존 기하/고도/경계 판정
        └── geo.py                   # 실제 지도 타일 수학 (Web Mercator)
```

## 실행 중 생성되는 파일

다음 파일은 실행 중 `/tmp`에 만들어지는 임시 파일이므로 GitHub에 올리지 않습니다.

```text
/tmp/realgazebo_gui.yaml
/tmp/realgazebo_gui_mixed.yaml
/tmp/realgazebo_spawn_manifest.json
/tmp/episode.json
/tmp/realgazebo_runs/run_*.jsonl      # 미션 기록 (재생 탭에서 사용)
/tmp/benchmark_results.csv            # 벤치마크 출력
~/.config/realgazebo_gui.json         # 사용자 설정 (세션 간 유지)
```

## GitHub 업로드 안내

이 작업공간 전체를 본인 GitHub 저장소로 올리는 절차입니다.
`.gitignore`가 빌드 산출물(`build/`, `install/`, `log/`), `__pycache__`, 개인 테스트 JSON(`scripts/file1.json`, `file2.json`),
구형 단독 데모(`scripts/scenario_*.py`), 대용량 STL 메시를 자동으로 제외하므로 `git add -A`로 안전하게 스테이징할 수 있습니다.

### 이번 업로드에 포함되는 변경

새로 추가되는 파일:

- `README.md`(이 문서), `SYSTEM_ARCHITECTURE_KO.txt`, `docs/images/`(설명서 스크린샷 18장)
- GUI 전체: `scripts/realgazebo_gui/`(app·backend·i18n·support)
- 에피소드/할당 계층: `scripts/episode_*.py`, `scripts/task_*.py`, `scripts/task_algorithms/`, `scripts/rover_direct_control.py`
- 도구: `scripts/gui_launcher.py`, `scripts/requirements-gui.txt`, `scripts/benchmark_allocation.py`,
  `scripts/docs_screenshots.py`, `scripts/tests/`(회귀 테스트 36개)
- 시뮬레이터 추가분: `src/realgazebo/launch/flat_one_drone.launch.py`, `src/realgazebo/worlds/flat_world.sdf`

수정되는 기존 파일:

- `.gitignore` — 위 제외 규칙 추가
- `scripts/run_realgazebo.sh`, `scripts/run_control_*.sh` — GUI(비 TTY) 실행 시 `docker exec`가 실패하지 않도록 `-it`/`-i` 자동 선택
- `src/drone_controller/drone_controller/drone_controller.py`, `src/manager/manager/px4_ros2.py` — PX4 Offboard 모드 유지에 필요한 TrajectorySetpoint 20 Hz 지속 발행

### 업로드 명령

본인 계정에 새 저장소를 만든 뒤, WSL 터미널에서:

```bash
cd /home/<user>/RealGazebo-ROS2
git remote add mine https://github.com/<내계정>/<저장소이름>.git
```

스테이징 → 확인 → 커밋 → 푸시:

```bash
git add -A
git status --short
git commit -m "Add RealGazebo PyQt GUI (7 tabs, allocation algorithms, zones, real-map basemap, i18n)"
git push -u mine "$(git branch --show-current):main"
```

현재 브랜치(예: `realgazebo-1.16.0`)의 내용이 본인 저장소의 `main` 브랜치로 올라갑니다.

- `git status --short` 결과에 `scripts/file*.json`, `scenario_*.py`, `__pycache__`가 **없는지** 확인하세요.
- `git remote -v`로 원본(SUV-Lab)이 아닌 **본인 원격(mine)** 에 푸시하는지 확인하세요.
- 이 저장소는 원본 RealGazebo-ROS2에서 파생되었으므로 공개 시 원본 프로젝트의 라이선스(`LICENSE`) 조건을 함께 유지해야 합니다.
- API 키(`ANTHROPIC_API_KEY`)는 코드/설정 어디에도 저장되지 않으며 환경 변수로만 사용됩니다 — 커밋에 포함될 것이 없습니다.

## 트러블슈팅

### PowerShell에서 `python3`가 인식되지 않음

Windows Python이 아니라 WSL Python을 사용해야 합니다.

```powershell
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/<user>/RealGazebo-ROS2 && python3 scripts/gui_launcher.py"
```

### `PyQt is required` 오류

```bash
python3 -m pip install --user -r scripts/requirements-gui.txt
```

### `No module named yaml` 또는 MURDTAP unavailable

```bash
python3 -m pip install --user PyYAML numpy
```

### 창이 표시되지 않음

- WSLg 또는 X server 실행 여부 확인
- `echo $DISPLAY` 확인
- Docker Desktop WSL integration 확인

### `the input device is not a TTY`

GUI는 터미널 TTY가 없는 프로세스로 Docker 명령을 실행합니다. 이 저장소의 `run_realgazebo.sh`는 입력이 TTY일 때만 `-it`, 그 외에는 `-i`를 사용하도록 수정되어 있습니다. GUI 저장소를 배치할 때 이 파일도 함께 적용해야 합니다.

### 상태 표는 보이지만 위치가 움직이지 않음

다음 토픽을 확인합니다.

```bash
docker exec -u user realgazebo bash -lc \
  "source /opt/ros/jazzy/setup.bash && \
   source /home/user/realgazebo/RealGazebo-ROS2/install/setup.bash && \
   ros2 topic echo /vehicle1/fmu/out/vehicle_local_position --once"
```

토픽 이름, 컨테이너 이름, `px4_msgs` 버전이 일치해야 합니다.

### 배터리가 표시되지 않음

```bash
docker exec -u user realgazebo bash -lc \
  "source /opt/ros/jazzy/setup.bash && \
   source /home/user/realgazebo/RealGazebo-ROS2/install/setup.bash && \
   ros2 topic echo /vehicle1/fmu/out/battery_status --once"
```

### Docker 컨테이너가 바로 종료됨

`시스템` 탭의 로그 또는 다음 명령으로 원인을 확인합니다.

```bash
docker ps -a
docker logs realgazebo
```

### 글자가 너무 크거나 작음

화면 상단의 `글자 크기`에서 `1x`부터 `2.5x`까지 변경합니다. 기본값은 `2x`입니다.


