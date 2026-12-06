# AIRBOT에 달아 본 2D LiDAR

<img src="../media/airbot_cloud.png" alt="실제 스캔을 한 좌표계에 모은 점군" width="610">

팔을 움직이는 동안 2D LiDAR로 거리를 재면, 같은 물체도 팔 자세에 따라 다른 곳에 있는 것처럼 보입니다. 그래서 각 스캔이 들어온 시각과 팔의 자세를 맞추고, 공통 좌표계로 변환해 점군을 쌓았습니다. 중간에 데이터가 멈출 때는 스캔이 얼마나 들어오고 처리 대기열에서 언제 빠지는지부터 기록했습니다. 대표 세션에서는 1,400건을 출력했고 최종 점군에 60,630점이 남았습니다.

<img src="../media/airbot_cloud_views.png" alt="점군을 위와 옆에서 본 모습" width="610">

- `lidar_scan_filter.py`는 샘플의 순서를 유지하면서 거리·방향·높이 조건에 맞지 않는 광선을 거릅니다.
- `cloud_data.py`는 ROS 메시지의 형식과 순서를 확인하고 좌표를 읽습니다.
- `box_mapping.py`는 이미 좌표 변환한 점군에서 바닥 평면과 바닥 위 물체 후보를 찾습니다.

저장소 루트에서 `python -m pytest -q tests/test_lidar_scan_filter.py tests/test_cloud_data.py tests/test_box_mapping.py`를 실행하면 합성 스캔으로 처리 과정을 확인할 수 있습니다. 위 점 수는 실물 수집 세션에서 저장된 개수입니다.
