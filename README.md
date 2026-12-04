# 김시온 · 로봇 소프트웨어

로봇을 설계하고, 직접 연결한 센서와 구동기가 의도한 대로 움직이는지 확인하는 일을 해 왔습니다. 여기에는 제가 맡았던 소프트웨어 중 입력과 출력, 판단 과정을 코드로 살펴볼 수 있는 부분을 모았습니다.

## 센서 취득과 현재 수업 프로젝트

| 프로젝트 | 제가 다룬 문제와 공개한 코드 |
| --- | --- |
| [AIRBOT · 2D LiDAR](https://github.com/gamsaon/gamsaon/tree/main/airbot_lidar) | 팔의 자세가 바뀌는 동안 받은 스캔을 한 좌표계에서 보려고 했습니다. 실제 대표 세션에서는 스캔 1,400건을 전달해 마지막 점군 60,630점을 저장했습니다. 공개 코드는 광선의 인덱스를 유지하는 필터, ROS 점군 메시지 해석, 기울어진 바닥에서 물체 후보를 구하는 부분입니다. 테스트에는 형상을 아는 합성 점군을 썼습니다. |
| [AVSIM · 제동 중 이동량 추정](https://github.com/gamsaon/gamsaon/tree/main/avsim_odometry) | 비전시스템설계 수업에서 경사로 제동 중 바퀴가 멈춘 것처럼 보이는 구간을 다뤘습니다. 휠 속도와 IMU 변화에 전방·측면 영상의 움직임을 대조합니다. 노면의 움직임과 카메라 회전, 한 물체만 움직이는 경우를 구분하는 입력을 함께 담았습니다. 검증 범위는 추정 모듈입니다. |
| [협동로봇설계 · 택배 검사 판정](https://github.com/gamsaon/gamsaon/tree/main/parcel_inspection) | 팀에서 제 담당은 회전 검사대의 센서 판정과 Panda 인계입니다. 두 영상에서 같은 라벨이 충분한 차이로 1위여야 결과를 넘깁니다. 코드로 일반·중량·취급주의 화물의 재검사, 보류, 적재면 선택을 확인할 수 있습니다. 실제 셀 연속 가동은 별도 단계입니다. |
| [협동로봇설계 · UR5e 블록 적층](https://github.com/gamsaon/ur5e/tree/main/ur5e_a3_grid) | 같은 수업의 중간 팀 프로젝트입니다. 기존 공개 저장소에서 격자 좌표, 적층 경로, 시뮬레이션 설정을 볼 수 있습니다. |

## 이전 프로젝트

| 프로젝트 | 제가 만든 부분 |
| --- | --- |
| [농작물 수확용 소프트 그리퍼 · 2024](https://github.com/gamsaon/gamsaon/tree/main/soft_gripper) | 압력 센서 네 개와 굽힘 센서 한 개를 읽고 센서별 필터를 적용했습니다. 값이 완만하게 변하는 것을 확인한 뒤 접촉과 닫힘 중단 조건을 정했습니다. 당시 필터와 판정 순서를 재생하는 코드를 실었습니다. GUI 통합은 팀원이 맡았습니다. |
| [V-REP 물류 분류기 · 2023](https://github.com/gamsaon/gamsaon/tree/main/vrep_sorter) | 색상 분류 코드와 분류기 모델을 만들어 컨베이어 분기를 맡았습니다. 색을 판독한 뒤 해당 위치에서 상자가 감지될 때만 밀어내고, 배출 센서에서 분류기를 복귀시켰습니다. 당시에는 공정을 나누어 시연했습니다. 보고서에 남은 Lua 코드를 센서 입력으로 다시 실행할 수 있게 옮겼습니다. |
| [X-ARM · 블록 파지와 5층 적층 경로 · 2022](https://github.com/gamsaon/gamsaon/tree/main/xarm_paths) | 팀에서 모션 제어를 맡았습니다. 여덟 파지점의 접근 방향과 관절 이동 순서를 정했고, 2층은 블록을 수직에 가깝게 놓으려고 2번 모터를 마지막에 움직였습니다. 보고서의 5개 층 명령표를 옮겨 동시 명령과 대기 시간을 순서대로 확인할 수 있습니다. |

## 개인 데이터 분석 프로젝트

[분기 예측의 순위 평가](https://github.com/gamsaon/gamsaon/tree/main/forecast_evaluation)에서는 개인 연구에 쓰는 평가 함수를 발췌했습니다. 예측 점수가 같을 때 경계에 걸린 종목에 가중치를 나누고, 실현 초과수익률과의 순위 상관 및 상위권 중복을 계산합니다. 예제에는 작은 합성 배열을 사용했습니다.

## 로컬에서 실행하기

저장소 최상위에서 Python 3.12와 Lua 5.3 이상을 사용합니다. Python 테스트와 Lua 테스트는 독립적으로 실행할 수 있습니다.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python -m pytest -q
lua vrep_sorter/test_sorter.lua
```

예를 들어 검사대 입력 두 개를 JSON으로 넣거나 3번 슬롯에서 2층으로 옮기는 X-ARM 명령 순서를 볼 수 있습니다.

```sh
printf '%s\n' '[{"N":0.91,"H":0.06,"F":0.03},{"N":0.90,"H":0.07,"F":0.03}]' | python -m parcel_inspection.label_decision --min-score 0.8 --min-margin 0.2
python -m xarm_paths.trace --slot 3 --layer 2
```
