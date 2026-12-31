<h1 align="center">김시온 · Sion Kim</h1>

<p align="center">
  <strong>Robotics Hardware, Electrical Integration &amp; Control · Hanyang Univ. ERICA</strong><br>
  회전부 배선·CAN 통신 진단·ROS 2 시스템 통합까지 하드웨어와 소프트웨어의 경계를 실물로 검증합니다.
</p>

<p align="center">
  <img alt="Shapr3D / CAD" src="https://img.shields.io/badge/Shapr3D%20%2F%20CAD-1E293B?style=flat-square">
  <img alt="KiCad" src="https://img.shields.io/badge/KiCad-1E293B?style=flat-square">
  <img alt="CAN / RS-485 / RS-232" src="https://img.shields.io/badge/CAN%20%2F%20RS--485%20%2F%20RS--232-1E293B?style=flat-square">
  <img alt="Arduino / I2C" src="https://img.shields.io/badge/Arduino%20%2F%20I2C-1E293B?style=flat-square">
  <img alt="Slip Ring &amp; Harness" src="https://img.shields.io/badge/Slip%20Ring%20%26%20Harness-1E293B?style=flat-square"><br>
  <img alt="ROS 2" src="https://img.shields.io/badge/ROS%202-0F766E?style=flat-square">
  <img alt="Python" src="https://img.shields.io/badge/Python-0F766E?style=flat-square">
  <img alt="C++" src="https://img.shields.io/badge/C%2B%2B-0F766E?style=flat-square">
  <img alt="MoveIt 2" src="https://img.shields.io/badge/MoveIt%202-0F766E?style=flat-square">
  <img alt="OpenCV" src="https://img.shields.io/badge/OpenCV-0F766E?style=flat-square">
</p>

<p align="center">
  <a href="https://github.com/gamsaon/box-palletizing">box-palletizing</a> · <a href="https://github.com/gamsaon/robotics-power-sensing-lab">robotics-power-sensing-lab</a> · <a href="https://github.com/gamsaon/rdd_robot">rdd_robot</a> · <a href="https://github.com/gamsaon/Additional-software">Additional-software</a> · <a href="https://github.com/gamsaon/ur5e">ur5e</a>
</p>

## Featured Projects

<table>
<tr>
  <td width="44%" align="center" valign="middle">
    <img src="media/card_inspection_cell.png" width="100%" alt="수업에서 통합한 NERO와 Panda, 원형 레일로 보강한 Y형 회전 검사대">
  </td>
  <td width="56%" valign="middle">
    <h3>01. 회전 검사대 &amp; NERO·Panda 검사 셀</h3>
    <ul>
      <li>검사판 모터 3대를 <strong>중공 슬립링 12접점</strong>에 배선하고 끝단 처짐을 줄이기 위해 원형 레일을 덧댔습니다.</li>
      <li>NERO <code>0x2A9</code>와 G2 <code>0x7FF→0x707</code>를 USB–CAN 두 채널로 분리해 <code>/joint_states</code>에 통합했습니다.</li>
      <li>실물 운전 41건 중 파지 30건의 부하를 비교했습니다.<br><code>+15</code> 기준으로는 <strong>3건</strong>(+7.65, −1.56, +2.40)을 놓칩니다.</li>
    </ul>
    <p><a href="https://github.com/gamsaon/box-palletizing">Repository</a> · <a href="https://github.com/gamsaon/box-palletizing/blob/main/docs/field_demo.md">시연 기록</a> · <a href="https://github.com/gamsaon/box-palletizing/blob/main/examples/pick_demo/README.md">장비 없는 실행 예제</a></p>
  </td>
</tr>
</table>

<table>
<tr>
  <td width="44%" align="center" valign="middle">
    <img src="media/card_rdd.png" width="100%" alt="시험 상자의 인쇄물을 가린 RDD 실물과 하차 기구 CAD">
  </td>
  <td width="56%" valign="middle">
    <h3>02. 실내 배송로봇 RING DING DONG</h3>
    <ul>
      <li>차체·컨베이어·볼스크루 리프트와 <strong>공칭 24 V</strong> 전장(PC 19 V)을 직접 설계했습니다.</li>
      <li>주행 드라이버 <code>RS-485</code> (57,600 baud)<br>MSB I/O <code>RS-232</code> (115,200 baud) · 입력 7점/출력 11점</li>
      <li>자율주행 팀원과 <code>base TF</code>를 맞췄습니다. 상자 한 개로 <strong>적재 → 주행 → 하차 → 복귀</strong>를 시연했습니다.</li>
    </ul>
    <p><a href="https://github.com/gamsaon/rdd_robot">Repository</a> · <a href="https://github.com/gamsaon/rdd_robot/blob/main/docs/NOETIC_MOCK.md">오프라인 모의 노드</a> · <a href="https://github.com/gamsaon/RDD_ros2">ROS 2 시뮬레이션</a></p>
  </td>
</tr>
</table>

<table>
<tr>
  <td width="44%" align="center" valign="middle">
    <img src="media/card_power_sensing.png" width="100%" alt="INA226 어댑터와 브레드보드에 배선한 LED·모터 PWM 시험 회로">
  </td>
  <td width="56%" valign="middle">
    <h3>03. 모터 전류 계측 &amp; KiCad 회로 설계</h3>
    <ul>
      <li>Arduino Uno로 LED와 모터의 PWM을 따로 제어하고 INA226과 <strong>0.05 Ω 션트</strong>로 전류를 읽었습니다.</li>
      <li>PC 합성 입력으로 읽기 오류를 재현하니 Web Serial에 평활값 <code>0.049 A</code>가 남고 상태만 <code>OK → NO</code>로 바뀌었습니다.</li>
      <li>KiCad로 설계한 L298 2채널, 24 V 8채널 드라이버와 IR2153 Mini Inverter는 모두 <strong>PCB 발주 전</strong>입니다.</li>
    </ul>
    <p><a href="https://github.com/gamsaon/robotics-power-sensing-lab">Repository</a> · <a href="https://github.com/gamsaon/robotics-power-sensing-lab/tree/main/circuits">KiCad 회로도</a> · <a href="https://github.com/gamsaon/robotics-power-sensing-lab/blob/main/tests/test_monitor.py">PC C++ 테스트</a></p>
  </td>
</tr>
</table>

## More Projects

<table>
<tr>
  <td width="50%" valign="top">
    <a href="https://github.com/gamsaon/gamsaon/tree/main/airbot_lidar"><img src="media/card_airbot.png" width="100%" alt="여러 자세의 LiDAR 스캔을 한 좌표계로 변환한 점군"></a>
    <h3><a href="https://github.com/gamsaon/gamsaon/tree/main/airbot_lidar">AIRBOT 2D LiDAR 점군</a></h3>
    <p>스캔 1,400건을 한 좌표계에 모아 60,630점을 얻었습니다. 필터와 변환은 <code>pytest</code>로 검증했습니다.</p>
  </td>
  <td width="50%" valign="top">
    <a href="https://github.com/gamsaon/ur5e"><img src="media/card_ur5e.png" width="100%" alt="블록 집기·적층 경로와 작업판 치수 도면"></a>
    <h3><a href="https://github.com/gamsaon/ur5e">UR5e 블록 적층</a></h3>
    <p>작업판 네 모서리로 4×6 격자를 맞췄습니다. MoveIt 2로 적층 경로의 충돌 여부를 검사했습니다.</p>
  </td>
</tr>
<tr>
  <td width="50%" valign="top">
    <a href="https://github.com/gamsaon/Additional-software"><img src="media/card_relay.png" width="100%" alt="ROS 2 명령에서 USB 릴레이의 색상 3채널과 모드 1채널로 이어지는 신호 경로"></a>
    <h3><a href="https://github.com/gamsaon/Additional-software">ROS 2 USB 릴레이 제어</a></h3>
    <p>4채널 중 1~3번으로 신호등 색을 고르고, 4번으로 점등과 점멸을 전환했습니다.</p>
  </td>
  <td width="50%" valign="top">
    <a href="https://github.com/ggh-png/EMOTIBOT"><img src="media/card_emotibot.png" width="100%" alt="EMOTIBOT 완성 기체와 카메라·NeoPixel 모듈"></a>
    <h3><a href="https://github.com/ggh-png/EMOTIBOT">EMOTIBOT</a></h3>
    <p>2023 ICT 공모전 <strong>대상(팀)</strong>. OpenCV로 가장 큰 얼굴을 우선 추적하고 NeoPixel로 상태를 표시했습니다.</p>
  </td>
</tr>
</table>

<details>
<summary>이 저장소에서 AIRBOT 코드 바로 실행해 보기 (pytest)</summary>

Python 3.12에서 이 저장소를 내려받은 뒤 최상위 폴더에서 실행합니다. 로봇이나 LiDAR 없이 합성 입력으로 스캔 필터, 점군의 좌표 처리와 물체 후보 추출을 확인합니다.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
pytest -q
```

[airbot_lidar](airbot_lidar/README.md) · [테스트 코드](tests/)

</details>
