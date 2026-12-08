# Conveyor Dynamic Grasping with Dobot + TurtleBot Logistics

**움직이는 컨베이어 벨트 위 물체를 속도 기반 위치 예측으로 동적 파지하는 로봇팔 시스템** (SSAFY 프로젝트, 2025-12)

Dynamic pick-and-place of objects moving on a conveyor belt with a Dobot arm and an Intel RealSense camera, sorted and stacked by color and height, linked to a TurtleBot delivery task queue.

> 영상 추가 예정

## 핵심: 컨베이어 동적 파지

```text
RealSense (color + depth)
   │  벨트 영역 ROI
   ▼
물체 검출 ──► 트리거 선(x = 370 px) 통과 순간 작업 시작
   │
   ├─ 픽셀 → 로봇 좌표 변환 (보정된 회전 −16.9°, 스케일, 오프셋)
   ├─ 깊이로 높이 측정 → 후보 높이(20–70 mm)로 스냅
   ├─ HSV 색 판별 (red / blue / yellow / white)
   ▼
위치 예측: p_pick = p_detect + v_belt · T_intercept
   (v_belt = 18.1 mm/s, 방향 7.33°, T_intercept = 4 s)
   ▼
팔을 예측 위치로 먼저 이동 → 남은 시간 대기(팔 이동 지연 0.9 s 보정) → 흡착 파지
   ▼
분류·적재 → 작업 완료 시 TCP로 TurtleBot에 신호
```

- **동적 파지:** 벨트 속도와 방향을 미리 측정하고, 검출 시점 위치에서 일정 시간 뒤의 위치를 예측해 팔이 먼저 가서 기다립니다.
- **분류·적재:** 색 블록은 색별 구역에 층층이 쌓고, 흰 블록은 높이에 따라 남은 공간이 가장 맞는 구역(Best-Fit)에 쌓습니다. 넘치거나 맞지 않으면 거부 구역으로 보냅니다.
- **웹 UI:** Flask + Socket.IO. 목표 수량 입력, 실시간 영상, 비상 정지, 원점 복귀.
- **TurtleBot 연동:** 적재가 끝나면 TCP 신호를 보내고, TurtleBot은 작업 큐와 배터리 상태를 관리하며 배송합니다.
- **YOLO OBB 실험:** 큐브의 위치와 회전 각도를 YOLOv8 OBB로 검출하는 방식도 시험했습니다(`dobot/test.py`, `dobot/best.pt`).

## 구성

| 경로 | 내용 |
|---|---|
| `dobot/final3.py` | 동적 파지, 분류·적재, 웹 서버, TurtleBot TCP 서버 |
| `dobot/index.html` | 작업 설정·모니터링 웹 화면 |
| `dobot/test.py`, `dobot/best.pt` | YOLOv8 OBB 큐브 검출 실험과 학습 가중치 |
| `turtlebot/job_queue_and_battery_monitor.py` | ROS 2 작업 큐, 배터리 모니터, Dobot 신호 수신 |
| `turtlebot/init_pose.py` | Nav2 초기 위치 설정 |
| `turtlebot/pjt.html` | TurtleBot 웹 대시보드 |

## 기술 스택

Python, OpenCV, Intel RealSense (pyrealsense2), pydobot, Ultralytics YOLOv8-OBB, Flask, Socket.IO, ROS 2, Nav2, TurtleBot
