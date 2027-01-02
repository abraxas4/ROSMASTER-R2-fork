# ROSMASTER R2 ROS Robot Python Programming for Jetson NANO 4GB/Orin NX SUPER/Orin NANO SUPER/RaspberryPi 5
![](https://github.com/YahboomTechnology/ROSMASTER-R2/blob/main/R2.jpg)
# Introduction
ROSMASTER R2 is a mobile car with Ackerman steering structure developed based on ROS robot operating system. It supports Jetson NANO, ORIN NX SUPER, ORIN NANO SUPER and Raspberry Pi 5 as main control boards. R2 is equipped with high-performance hardware configurations such as laser radar, depth camera, voice interaction module, 520 motor racing rubber tire, which can realize robot mapping navigation, obstacle avoidance, automatic driving, human feature action recognition, voice interaction control and other functions. It also supports mobile phone APP, wireless handle, ROS operating system, computer keyboard and other remote control methods. And we will provide 105 lesson teaching videos and many source codes for users' reference.
# Features
* Professional Ackerman steering structure
1) One HQ metal steering gear and two 520 motors plus special aluminum alloy brackets.
2) Professional racing tires are used and anti-collision strips are installed in the front of the car body, which is suitable for robot car competitions.

* Professional hardware configuration
1) The multi-functional expansion board is compatible with four motherboards: Jetson NANO, Jetson Orin NANO SUPER, Jetson Orin NX SUPER and Raspberry Pi 5.
2) Various accessories such as lidar (SLAM A1/YDLIDAR 4ROS), depth camera, voice interaction module and 7-inch display screen can be selected by users.

* Based on (ROS2) robot operating system
1) Python programming.
2) The MediaPipe development framework is used to complete the hand and face detection, 3D detection and recognition functions.
3) It can easily obtain depth image data and point cloud images, complete depth learning and use algorithms to achieve some AI functions.

* Multiple functions and remote control methods
1) R2 robot can realize 3D visual mapping navigation, lidar obstacle avoidance, visual recognition, target tracking, voice recognition interaction, Autopilot and other functions.
2) Support mobile phone APP, wireless handle, ROS operating system, computer keyboard, jupyterLab web page programming control.

# Required Best Buy Links
[By on Yahboom website](https://category.yahboom.net/products/rosmaster-r2)

# Please Contact Us
If you have any problem when using our robot after checking the tutorial, please contact us.

### Facebook: 
https://www.facebook.com/yahboomcar/ 
  
https://www.facebook.com/yahboomtech

### Technical support email: 
support@yahboom.com

---

## Git으로 코드 관리 + Rover에서 git pull만 받기 (추가)

이 fork는 **실제 ROS 코드도 git으로 관리**할 수 있도록 구조를 추가했습니다.

자세한 내용은 [DEVELOPMENT.md](DEVELOPMENT.md) 를 참고하세요.

> **2027-01-02 현재:** 로봇은 Docker 없이 ROS 2 Humble을 직접(native) 실행합니다(`scripts/native_ros_setup.bash`, 런타임 워크스페이스 `~/yahboomcar_ros2_ws/yahboomcar_ws`). 저장 맵 주행은 `bash scripts/start_saved_map_nav.sh --rviz` 또는 바탕화면 "R2 운용" 앱, 맵핑은 Cartographer입니다. 방향과 결정 문서는 `docs/R2_방향.html`, 스크립트 설명은 `scripts/README.md`를 보세요. 아래 Docker 설명은 예전 방식입니다.

### 빠른 개요 (Jetson Orin)

**로버에서 업데이트 받기:**
```bash
cd /home/jetson/ROSMASTER-R2-fork
bash scripts/update_code.sh
```

**PC에서 개발 후 push:**
```bash
# code/yahboomcar_ros2_ws/src/ 안의 패키지 수정
git add .
git commit -m "update"
git push origin main
```

Google Drive의 `5.Code` 를 `code/yahboomcar_ros2_ws/src/` 로 복사해서 사용하세요.

Docker 스크립트는 `scripts/run_docker.sh` 를 참고 (워크스페이스 마운트 포함).

