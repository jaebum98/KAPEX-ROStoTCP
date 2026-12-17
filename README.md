# ROStoTCP

ROStoTCP는 ROS 2와 Humanoid RMS 사이의 TCP JSON 브리지입니다. 위치·주행 상태·경로를 구독해 RMS에 보내고, RMS에서 받은 목표·초기 위치·취소 명령을 ROS 2에 전달합니다. 카메라 송출을 켜면 ROS 이미지 입력을 Janus로 보냅니다.

## 빌드와 실행

**권장 설치 위치**는 로봇의 ROS 2 PC입니다. 로봇의 ROS 2 토픽과 서비스에 접근할 수 있다면 외부 PC에서도 실행할 수 있습니다.

ROS 2 Humble 환경에서 [설정 파일](src/config.json)의 `server`와 `port`를 RMS의 TCP 수신 주소와 포트에 맞춥니다. KAPEX_Library 루트에서 다음 명령을 실행합니다.

```bash
cd ROStoTCP
source /opt/ros/humble/setup.bash
colcon build --packages-select ros_to_tcp
source install/setup.bash
ros2 run ros_to_tcp ros_to_tcp_node
```

노드는 `ros_to_tcp` 패키지의 설치된 `share/ros_to_tcp/config.json`을 읽습니다. 소스의 설정 파일을 수정한 뒤 다시 빌드하면 설치본에 반영됩니다.

## ROS 2 연결 확인

```bash
ros2 node info /ros_to_tcp_node
```

