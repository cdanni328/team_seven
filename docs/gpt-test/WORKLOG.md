# 검증 기록

1. check-yolo의 ac8baf1에서 gpt-test 분기. 두 개의 로컬 rosbag에서 SQP·전환 로그와 메시지 주기 추출.
2. 12월 16일 저장 경로에 두 박스를 놓고 회피 경로, 제동 거리, 차체 간섭 검사 및 주시 거리 변경을 반복 평가. 중간 조건의 CSV는 보고서와 같은 폴더에 보관.
3. 최종 후보로 서로 다른 400개 배치 평가. 두 rosbag의 실패 구간 스냅샷 재계산. ROS 통합 시험과 단순 모델의 결과를 분리해 보고서에 기록.
4. 노트북에서 lap_planner·course_bringup·course_sim 빌드 및 lap_planner 단위 테스트 73개 통과. Jetson 실차 적용과 지연 재측정은 미실시.
