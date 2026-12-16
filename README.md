# E2E 자율주행 - 실제 환경

## 초기 환경설정
```
git clone https://github.com/SKKUAutoLab/E2E-Driving.git
cd ~/E2E-Driving
sh install.sh
source ~/.bashrc
```


## 초기 환경설정
```
cd ~/E2E-Driving
export AMENT_PREFIX_PATH=''
export CMAKE_PREFIX_PATH=''
source /opt/ros/humble/setup.bash
rosdep install -i --from-path src --rosdistro humble -y
```


## 패키지 빌드
```
cd ~/E2E-Driving
source /opt/ros/humble/setup.bash
colcon build --packages-select interfaces_pkg --allow-overriding interfaces_pkg 
source install/local_setup.bash

colcon build --symlink-install --packages-select camera_perception_pkg --allow-overriding camera_perception_pkg 
source install/local_setup.bash

colcon build --symlink-install --packages-select serial_communication_pkg --allow-overriding serial_communication_pkg
source install/local_setup.bash

colcon build --symlink-install --packages-select e2e_pkg --allow-overriding e2e_pkg
source install/local_setup.bash
```
