# 김시온 · Sion Kim

**로봇 기구·전장 설계 및 시스템 통합**<br>
한양대학교 ERICA 로봇융합전공 · ROAS 플랫폼개발팀<br>
회전부에 전원과 신호를 어떻게 넘길지 설계하고, CAN 응답을 확인해 로봇의 상태를 ROS 2에서 한 모델로 볼 수 있게 연결합니다.

**코드 바로가기**　[검사 셀](https://github.com/gamsaon/box-palletizing) · [전류 계측](https://github.com/gamsaon/robotics-power-sensing-lab) · [RDD](https://github.com/gamsaon/rdd_robot) · [USB 릴레이](https://github.com/gamsaon/Additional-software) · [AIRBOT](https://github.com/gamsaon/gamsaon) · [UR5e](https://github.com/gamsaon/ur5e)

## 01　[회전 검사대와 NERO·Panda 검사 셀](https://github.com/gamsaon/box-palletizing)

검사판 세 개가 함께 회전해도 모터 선이 꼬이지 않도록 중공 슬립링 12접점을 모터 한 대에 네 가닥씩 나눠 썼습니다. 검사대의 기구·전장과 NERO 쪽 이송 및 통합을 맡았습니다. Panda가 상자 한 개를 인수해 적재한 것은 팀 시연 결과입니다.

**팔과 그리퍼의 모터 번호가 둘 다 7이었습니다.** 손목을 경유했을 때는 3초 동안 7번 관절 위치(`0x2A9`)가 600건 들어왔지만 G2의 주소 조회에는 응답이 없었습니다. 팔과 그리퍼에 USB–CAN 변환기를 하나씩 연결하자 두 번의 조회(`0x7FF`)에 모두 `0x707`로 응답했습니다. 두 채널에서 받은 관절과 손가락 위치를 `/joint_states`로 합쳤습니다.

**실제로 잡았는데 부하 기준을 넘지 못한 경우도 있었습니다.** 실물 운전 41건 중 작업자가 파지를 확인한 30건을 다시 봤습니다. 부하 변화량을 +15 이상으로 잡으면 세 건(+7.65, −1.56, +2.40)이 빠졌습니다. 그래서 파지 여부를 판단할 때 개도와 접촉 신호를 함께 비교해 보고 싶습니다.

[장비 없이 집기 후보를 확인하는 예제](https://github.com/gamsaon/box-palletizing/blob/main/examples/pick_demo/README.md)에서는 합성 영상으로 후보를 고르는 과정을 재현합니다. 실물 로봇에는 명령을 보내지 않습니다.

## 02　[실내 배송로봇 RDD](https://github.com/gamsaon/rdd_robot)

상자를 싣고 바닥에 내려놓는 데 필요한 동작부터 정했습니다. 모터와 배터리를 고르고 차체와 상하차 기구를 설계했습니다. 조립과 배선 후에는 센서와 모터를 하나씩 시험하고 Python으로 상하차 순서를 작성했습니다.

| 연결 대상 | 직렬 통신 | 주고받는 정보 |
| --- | --- | --- |
| 주행 모터 드라이버 | RS-485 · 57,600 baud | 바퀴 구동 명령과 피드백 |
| MSB I/O 보드 | RS-232 · 115,200 baud | 상태 명령 1바이트, 응답 2바이트(상태·오류) |

보드에 정의한 물리 I/O는 **입력 7점·출력 11점**입니다. 통합할 때는 자율주행을 맡은 팀원과 센서 장착 위치와 차체 좌표계(TF)를 맞췄습니다. 팀 시연에서 상자 한 개를 싣고 출발해 목적지에서 하차한 뒤 복귀했습니다.

## 03　[모터 전류 계측과 회로 설계](https://github.com/gamsaon/robotics-power-sensing-lab)

Arduino Uno로 LED와 모터의 PWM을 따로 조절하고 INA226으로 션트 전압을 읽어 브라우저에서 전류를 확인했습니다.

같은 펌웨어에 PC에서 합성 입력을 넣어 보니, 표시값이 0.049 A로 유지돼도 센서 읽기 상태는 `OK`에서 `NO`로 바뀌었습니다. 마지막 유효값이 남기 때문입니다. 저장소에서 이 상황을 장비 없이 재현할 수 있습니다.

[KiCad 회로도](https://github.com/gamsaon/robotics-power-sensing-lab/tree/main/circuits)에는 L298 2채널, 24 V 8채널 드라이버와 IR2153 인버터의 전원·제어 경로를 정리했습니다. 세 설계 모두 실물 PCB 발주 전 단계입니다.

## 그 밖의 프로젝트

| 프로젝트 | 내용 |
| --- | --- |
| [AIRBOT · LiDAR](https://github.com/gamsaon/gamsaon/tree/main/airbot_lidar) | 팔 자세와 스캔 시각을 맞춰 여러 위치의 데이터를 한 좌표계에 모았습니다. 대표 세션의 스캔 1,400건에서 최종 점군 60,630점을 저장했습니다. |
| [Additional-software](https://github.com/gamsaon/Additional-software) | ROS 2에서 USB 릴레이로 신호등 색상과 점멸을 제어하는 도구입니다. |
| [UR5e](https://github.com/gamsaon/ur5e) | 격자 위치와 층별 높이로 블록의 집기·적층·복귀 경로를 만들고 MoveIt으로 충돌 조건을 확인했습니다. |
| [EMOTIBOT](https://github.com/ggh-png/EMOTIBOT) | OpenCV로 얼굴 위치를 구해 시선 제어에 연결한 팀 프로젝트입니다. 2023 ICT 융합 프로젝트 공모전에서 팀으로 대상을 받았습니다. |

<img src="media/airbot_cloud.png" alt="AIRBOT의 여러 자세에서 수집한 LiDAR 점군" width="510">

### 이 저장소에서 AIRBOT 코드 시험하기

저장소 최상위 폴더에서 Python 3.12로 실행합니다. 합성 입력으로 스캔 필터와 좌표 변환, 물체 후보 추출을 확인합니다.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
pytest -q
```
