# 김시온

## RDD · RS-485 통신과 상하차 제어

RDD에서 센서 입력을 받고 모터에 명령을 보내는 부분을 맡았습니다. RS-485 패킷과 컨베이어·리프트의 동작 순서를 정하고 Python으로 작성했습니다. 센서와 모터는 하나씩 시험한 뒤 자율주행 담당 팀원에게 넘겼습니다. 처음 통합했을 때는 I/O는 됐는데 주행이 안 됐습니다. 팀원과 센서와 차체의 좌표계(TF)를 대조해 맞췄고, 이후 적재부터 하차와 복귀까지 확인했습니다.

팀 작업 환경은 [rdd_robot](https://github.com/gamsaon/rdd_robot)에 있습니다. 장비 없이 입력과 응답을 확인하는 모의 노드도 볼 수 있습니다.

## AIRBOT · LiDAR 스캔을 점군으로 바꾸기

<img src="media/airbot_cloud.png" alt="여러 자세의 LiDAR 스캔을 한 좌표계에 모아 만든 점군" width="555">

팔이 움직이면 같은 물체도 스캔마다 다른 위치에 찍힙니다. 스캔 시각에 해당하는 팔 자세를 찾아 공통 좌표계로 변환했습니다. 수집 중간에 데이터가 빠졌을 때는 대기열 로그를 보고 처리 간격을 조정했습니다. 대표 세션에서 스캔 1,400건을 출력했고 마지막 점군에 60,630점을 저장했습니다.

[airbot_lidar](airbot_lidar)에 스캔 필터, ROS 메시지에서 좌표 읽기, 바닥 위 물체 후보 찾기를 정리했습니다.

## UR5e · 블록 적층 경로

<img src="media/ur5e_path.png" alt="UR5e 블록 집기와 적층 경로 시각화" width="320">

팀 과제에서 격자 위치와 층별 높이를 입력으로 받아 집기·적층·복귀 경로를 만들었습니다. MoveIt으로 경로와 충돌 조건을 확인한 뒤 실제 UR5e에서 시연했습니다. [ur5e](https://github.com/gamsaon/ur5e)에 격자 설정, 경로 코드와 실행 환경이 있습니다.

## EMOTIBOT · 얼굴 추적과 음성 응답

팀에서는 OpenCV 얼굴 위치를 시선 제어에 넘기고, 음성 인식과 음성 응답을 ROS Noetic 노드로 연결했습니다. 노드 구성과 실행 순서는 [EMOTIBOT](https://github.com/ggh-png/EMOTIBOT)에 있습니다.

## AIRBOT 코드 확인하기

Python 3.12에서 합성 입력으로 필터와 점군 처리를 실행할 수 있습니다.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python -m pytest -q
```
