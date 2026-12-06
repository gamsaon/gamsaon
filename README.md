# 김시온

안녕하세요. 한양대학교 ERICA에서 로봇융합을 전공하고 있습니다. 저는 로봇이 어떤 동작을 해야 하는지 정하고, 그 동작에 맞춰 기구와 전장을 만들고 실제로 움직여 보는 걸 좋아합니다. 조립이 끝난 뒤 핀이나 케이블이 걸려 다시 만든 일이 있어서, 요즘은 도면을 그릴 때 머릿속으로 조립부터 해봅니다.

## 실내 배송로봇 RDD

<img src="media/rdd_robot.png" alt="완성한 RDD 배송로봇" width="360"> <img src="media/rdd_unload.png" alt="RDD가 상자를 바닥에 내려놓는 실물 시연" width="290">

처음에는 상자를 어떻게 바닥에 내려놓을지부터 막혔습니다. 그래서 컨베이어 끝에 볼스크루 리프트를 붙이는 구조를 생각했고, 차체와 전장을 맡아 모터·배터리 선정부터 가공 발주, 조립, 배선까지 했습니다. 주요 장치를 공칭 24 V로 맞추고 PC용 전원은 19 V로 변환했습니다. RS-485로 I/O를 읽고 제어하는 Python 코드를 만들었고, 자율주행을 맡은 팀원과 TF를 맞춰 적재·출발·하차·복귀를 시연했습니다.

[RDD 실물과 저장소 안내](https://github.com/gamsaon/rdd_robot)

## AIRBOT 팔로 2D LiDAR 스캔하기

<img src="media/airbot_cloud.png" alt="AIRBOT으로 취득한 3D 점군" width="555">

팔에 2D LiDAR를 달고 움직이면서 여러 방향에서 잰 거리를 한 좌표계에 모았습니다. 스캔이 중간에 빠지기 시작해서, 어느 단계에서 빠지는지 로그를 남기고 처리 간격을 조정했습니다. 대표 세션에서 스캔 1,400건이 출력으로 이어졌고 마지막 점군에 60,630점이 저장됐습니다. [airbot_lidar](airbot_lidar)에는 스캔 필터와 점군을 읽고 처리하는 코드를 정리했습니다.

## UR5e 블록 적층

<img src="media/ur5e_path.png" alt="UR5e 팀 프로젝트의 적층 경로 시각화" width="320">

협동로봇설계 수업에서 팀으로 UR5e와 DH AG95를 사용해 블록을 쌓았습니다. 격자에서 블록을 집는 위치와 층마다 놓는 높이를 정했고, MoveIt 경로를 확인한 뒤 수업 장비에서 시연했습니다. [ur5e](https://github.com/gamsaon/ur5e)에서 격자 도면과 경로, 실행 환경을 볼 수 있습니다.

## 팀 프로젝트 수상

EMOTIBOT 팀으로 디바이스마트 2023 ICT 융합 프로젝트 공모전에서 대상을 받았습니다. 로봇이 얼굴을 따라 움직이고 음성으로 응답하는 팀 프로젝트였습니다. [팀 저장소](https://github.com/ggh-png/EMOTIBOT) · [공식 수상 결과](https://www.devicemart.co.kr/board/view?id=award_board&seq=124891)

## 코드 확인하기

이 저장소는 Python 3.12에서 확인했습니다. 아래 시험은 장치 없이 실행할 수 있습니다.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python -m pytest -q
```
