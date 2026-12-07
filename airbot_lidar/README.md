# AIRBOT LiDAR 스캔 처리

<img src="../media/airbot_cloud.png" alt="실제 스캔을 한 좌표계에 모은 점군" width="610">

팔이 움직이는 동안 받은 스캔을 저장하려면 스캔이 들어온 시각의 관절 자세가 필요했습니다. ROS 2 TF로 각 스캔을 공통 좌표계로 바꿨습니다. 데이터가 중간에 끊겼을 때는 대기열에서 누락이 생기는 시점을 로그로 찾아 처리 간격을 조정했습니다. 대표 수집 세션에서는 스캔 1,400건을 출력해 점군 60,630점을 저장했습니다.

<img src="../media/airbot_cloud_views.png" alt="같은 점군의 위·옆 투영" width="610">

- [lidar_scan_filter.py](lidar_scan_filter.py)에서 거리·방향·높이 조건을 적용합니다. 스캔 배열의 순서와 길이는 유지합니다.
- [cloud_data.py](cloud_data.py)에서 ROS 메시지의 필드와 바이트 순서를 확인해 좌표를 읽습니다.
- [box_mapping.py](box_mapping.py)에서 좌표 변환을 마친 점군의 바닥 평면과 그 위에 놓인 물체 후보를 찾습니다.

저장소 루트에서 `python -m pytest -q tests/test_lidar_scan_filter.py tests/test_cloud_data.py tests/test_box_mapping.py`를 실행하면 합성 스캔과 점군으로 위 세 가지를 확인할 수 있습니다.
