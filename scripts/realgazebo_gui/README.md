# RealGazebo GUI Package

이 디렉터리는 PyQt 기반 GUI 런처 구현을 담습니다.

- `app.py`: PyQt 화면 전체 — 7개 탭(시뮬레이션/운영/재생/에피소드/작업 할당/코파일럿/시스템),
  COP 라이브 맵(궤적·펄스·할당 라인·지오펜스 존), 미션 타임라인, 수렴 스파크라인,
  재할당 대응안(COA) 다이얼로그, 자동화 룰 엔진, 미션 레코더/리플레이, 설정 영속화
- `backend.py`: YAML/manifest, Docker/ROS 명령 생성, episode JSON 처리, 스택 점검 명령
- `i18n.py`: 언어 설정(한국어/English/日本語/中文) — 한국어 키 기반 번역 사전과 위젯 일괄 번역
- `support/agent_status_monitor.py`: ROS2 토픽 기반 상태 모니터 (link_state ok/stale/lost 워치독 포함)
- `support/mission_checks.py`: 작업/할당 사전 검사와 지표 계산
- `support/scenario_store.py`: GUI 시나리오 저장/불러오기 (존·시간창 포함)
- `support/zones.py`: 지오펜스 존 기하 — 다각형/원형, 고도 밴드, 경계 거리, 선분-존 교차
- `support/geo.py`: 실제 지도 언더레이용 Web Mercator 타일 수학 (위경도↔월드 좌표↔타일)

기존 실행 명령인 `python3 scripts/gui_launcher.py`는 유지됩니다.
패키지 방식으로 실행하려면 `cd scripts && python3 -m realgazebo_gui`를 사용할 수 있습니다.

사용자 설정(글자 크기, 컨테이너, 알고리즘, 룰 등)은 `~/.config/realgazebo_gui.json`에 저장됩니다.
회귀 테스트는 `python3 scripts/tests/run_tests.py`로 실행합니다.
