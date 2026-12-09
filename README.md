# AI Vision · ROS 2 Smart Logistics: Conveyor Dynamic Grasping

**움직이는 컨베이어 위 물체를 멈추지 않고 집어 분류·적재하고, 자율주행 로봇으로 운송하는 물류 입고 자동화 시스템**

Dynamic picking of objects on a moving conveyor with a Dobot Magician and an Intel RealSense D435i, sorting and stacking by type, then autonomous delivery with a TurtleBot3 (ROS 2 Nav2).

<p align="center">
  <img src="media/dynamic_pick_top.gif" width="49%" alt="Dynamic picking, top view">
  <img src="media/pick_and_stack_side.gif" width="24%" alt="Pick and stack, side view">
  <img src="media/turtlebot_delivery.gif" width="24%" alt="TurtleBot delivery">
</p>

| 영상 | 내용 |
|---|---|
| [dynamic_pick_top.mp4](media/dynamic_pick_top.mp4) | 위에서 본 동적 파지와 색별 적재 (1분 30초) |
| [pick_and_stack_side.mp4](media/pick_and_stack_side.mp4) | 옆에서 본 컨베이어 파지와 높이별 적재 (1분 30초) |
| [dashboard.mp4](media/dashboard.mp4) | 디지털 트윈 웹 대시보드 (1분 30초) |
| [turtlebot_delivery.mp4](media/turtlebot_delivery.mp4) | TurtleBot3 자율 운송 (2배속) |
| [YouTube: 두봇 동적 파지 시연](https://youtu.be/Z0qvafFUvIA) | 동적 파지 전체 시연 |
| [YouTube: 터틀봇 자율주행](https://youtu.be/uVL--Iv8C4A) | TurtleBot3 자율주행 전체 시연 |
| [YouTube: 두봇 4배속](https://youtu.be/IaIccmpPIqI) · [터틀봇 4배속](https://youtube.com/shorts/k5Oa1lN6XsI) | 빠른 요약 |

## 프로젝트 정보

| 항목 | 내용 |
|---|---|
| 과정 | SSAFY 14기 관통 프로젝트 (2025-11–12, 2인 팀) |
| 본인 역할 | **비전(YOLO, RealSense)과 비전-로봇 연동**: 좌표 보정, 동적 파지, Dobot 제어, 디지털 트윈 대시보드 |
| 팀원 역할 | ROS 2와 TurtleBot3 자율주행, 작업 큐 |
| 하드웨어 | Dobot Magician, TurtleBot3 Waffle Pi, Intel RealSense D435i, 컨베이어 벨트 (Raspberry Pi 제어) |
| 소프트웨어 | Python, OpenCV, YOLO, pyrealsense2, Flask + Socket.IO, ROS 2 Humble, Nav2, SLAM |

## 배경과 목표

이커머스 성장으로 물류량은 늘었지만 물류 센터는 인력이 부족하고, 수동 적재와 이송은 반복 노동과 실수가 많습니다.
이 프로젝트는 **컨베이어 → 로봇 적재 → 자율 이송**으로 이어지는 입고 공정을 무인화하는 것을 목표로 했습니다.

<p align="center"><img src="media/slide_overview.jpg" width="80%" alt="System overview"></p>

## 시스템 구성

<p align="center"><img src="media/slide_architecture.jpg" width="90%" alt="System architecture"></p>

| 구성 | 역할 |
|---|---|
| **PC1 (Windows)** | 메인 제어와 비전. RealSense 영상 처리, Dobot 제어, Flask 웹 서버 (`dobot/final3.py`) |
| **PC2 (Ubuntu 22.04, ROS 2 Humble)** | TurtleBot3 Nav2 Action Client, 작업 큐와 배터리 관리 (`turtlebot/job_queue_and_battery_monitor.py`) |
| **Raspberry Pi** | 컨베이어 벨트 GPIO 제어와 버튼 |
| **웹 대시보드** | Dobot 디지털 트윈(실시간 3D, 비상 정지, 원점 복귀), TurtleBot 원격 조작(조이스틱, 실시간 지도) |

PC1과 PC2는 TCP 소켓으로 명령과 상태를 주고받고, 웹과는 WebSocket(Flask-SocketIO, rosbridge)으로 연결합니다.

## 핵심 기술

### 1. 무빙 컨베이어 동적 파지 (Dynamic Picking)

처음 계획은 물체를 인식하면 **컨베이어를 멈추고** 집는 방식이었습니다. 최종 시스템은 벨트를 멈추지 않고, 물체가 일정 시간 뒤 있을 위치를 예측해 팔이 먼저 가서 집습니다.

```text
v = (v·cos θ, v·sin θ)                     벨트 속도 18.1 mm/s, 방향 θ = 7.33°
p_pick = p_detect + v · Δt                 Δt = 4 s 뒤의 위치 예측
```

1. 물체가 화면의 트리거 선을 지나는 순간 위치·높이·색을 측정합니다.
2. 4초 뒤 위치로 팔을 미리 보내고, 남은 시간을 기다렸다가(팔 이동 지연 0.9 s 보정) 흡착 그리퍼로 집습니다.
3. 정지 없이 연속으로 집을 수 있어 처리량이 늘었습니다.

<p align="center"><img src="media/slide_dynamic_picking.jpg" width="80%" alt="Dynamic picking"></p>

### 2. 비전-로봇 좌표계 보정

카메라 시야각 때문에 물체가 높을수록 좌표가 어긋납니다. 높이에 비례하는 보정 계수(α)를 구해 보정하고, 2점 보정으로 픽셀 좌표를 로봇 좌표로 바꿉니다.

```text
Corrected_X = Measured_X − Height × α_x    (Y도 동일)
[robot] = R(−16.9°) · s · [pixel] + offset
```

<p align="center"><img src="media/slide_calibration.jpg" width="80%" alt="Coordinate calibration"></p>

### 3. 인식과 분류·적재

- **인식:** 깊이로 높이를 재서 정해진 큐브 높이(20–70 mm)로 맞추고, 색은 HSV로 판별합니다.
- **YOLO:** 커스텀 데이터를 라벨링(Roboflow)해 박스 분류를 학습했고, YOLOv8 OBB로 큐브의 위치와 회전 각도를 검출하는 실험도 했습니다(`dobot/test.py`, `dobot/best.pt`).
- **적재:** 색 블록은 색별 구역에 층층이 쌓고, 흰 블록은 높이를 보고 남은 공간이 가장 잘 맞는 구역(Best-Fit)에 쌓습니다. 넘치면 거부 구역으로 보냅니다.

### 4. Multi-Thread 비동기 통신과 작업 제어

단일 스레드에서는 TCP 수신을 기다리는 동안 로봇 제어가 멈추는 문제(데드락)가 있었습니다. 통신 스레드와 제어 스레드를 나누고 FIFO 작업 큐로 연결해, 주행 중에도 명령이 빠지지 않게 했습니다.

<p align="center"><img src="media/slide_multithread.jpg" width="80%" alt="Multi-thread"></p>

### 5. 웹 대시보드와 TurtleBot 운송

<p align="center">
  <img src="media/dashboard.gif" width="58%" alt="Digital twin dashboard">
  <img src="media/turtlebot_dashboard.png" width="38%" alt="TurtleBot dashboard">
</p>

- **Dobot 디지털 트윈:** 적재 상태를 실시간 3D로 보여 주고, 목표 수량 입력, 비상 정지, 원점 복귀를 지원합니다.
- **TurtleBot:** 적재가 끝나면 신호를 받아 SLAM 지도 위에서 지정 구역(A/B/C)으로 자율주행해 운송합니다.

## 한계와 발전 방향

| 한계 | 발전 방향 |
|---|---|
| 1차원 적재: 공간 효율을 고려하지 않음 | 3D Bin Packing으로 부피(XYZ)와 남은 공간을 계산해 적재 |
| 개방 루프 제어: 파지 성공 여부를 확인하지 않음 | 파지 성공을 확인하는 Closed-Loop 피드백 |
| 시간 기반 로직: 정해진 시간만큼 대기 | 센서 기반 Event-Driven 동작 |
| 로봇팔과 TurtleBot 사이 물리적 단절: 사람이 옮김 | 시뮬레이션(Gazebo, RoboDK) 디지털 트윈으로 전 공정 무인화 검증 |

## 코드 구성

| 경로 | 내용 |
|---|---|
| `dobot/final3.py` | 동적 파지, 분류·적재, Flask 웹 서버, TurtleBot TCP 서버 |
| `dobot/index.html` | 디지털 트윈 웹 대시보드 |
| `dobot/test.py`, `dobot/best.pt` | YOLOv8 OBB 큐브 검출 실험과 가중치 |
| `turtlebot/job_queue_and_battery_monitor.py` | ROS 2 작업 큐, 배터리 모니터, Dobot 신호 수신, Nav2 이동 |
| `turtlebot/init_pose.py` | Nav2 초기 위치 설정 |
| `turtlebot/pjt.html` | TurtleBot 원격 조작 웹 화면 |
| `media/` | 시연 영상(소리 없음), GIF, 발표 자료 슬라이드 |
