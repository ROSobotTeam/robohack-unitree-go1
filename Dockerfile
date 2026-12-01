FROM ros:humble-ros-base-jammy AS ros_base

SHELL ["/bin/bash", "-c"]

# Download the signed Ubuntu and ROS package indexes over HTTPS.
RUN sed -i -e 's|http://archive.ubuntu.com/ubuntu|https://mirror.yandex.ru/ubuntu|g' \
           -e 's|http://security.ubuntu.com/ubuntu|https://mirror.yandex.ru/ubuntu|g' /etc/apt/sources.list \
    && find /etc/apt/sources.list.d -maxdepth 1 \( -name '*.list' -o -name '*.sources' \) \
       -exec sed -i 's|https\?://packages.ros.org/ros2/ubuntu|https://repo.ros2.org/ubuntu/main|g' {} + \
    && printf '%s\n' 'Acquire::Retries "1";' 'Acquire::https::Timeout "30";' > /etc/apt/apt.conf.d/70t5audittransport

FROM ros_base AS interfaces

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential git python3-colcon-common-extensions \
        ros-humble-rosidl-default-generators ros-humble-rosidl-generator-dds-idl \
    && rm -rf /var/lib/apt/lists/*

ARG UNITREE_REF=668d1ec5a05d1c38d3306bdca7d59f2ba3581a88
WORKDIR /opt/unitree_ws
RUN git init /tmp/unitree_ros2 \
    && git -C /tmp/unitree_ros2 fetch --depth 1 \
        https://github.com/unitreerobotics/unitree_ros2.git "$UNITREE_REF" \
    && git -C /tmp/unitree_ros2 checkout --detach FETCH_HEAD \
    && mkdir -p src \
    && cp -a /tmp/unitree_ros2/cyclonedds_ws/src/unitree/unitree_go src/ \
    && source /opt/ros/humble/setup.bash \
    && colcon build --packages-select unitree_go --merge-install \
        --cmake-args -DBUILD_TESTING=OFF

FROM ros_base AS solution_base

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-pip libgl1 libglfw3 \
        ros-humble-rmw-cyclonedds-cpp ros-humble-rosidl-default-runtime \
        ros-humble-navigation2 ros-humble-nav2-bringup \
        ros-humble-slam-toolbox ros-humble-cv-bridge python3-opencv \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-cache-dir "numpy==1.26.4" "mujoco==3.3.7" \
    && useradd --create-home --uid 10001 participant

RUN python3 -m pip install --no-cache-dir --no-deps "scipy==1.11.4"

FROM solution_base AS t5_navigation
WORKDIR /opt/t5_ws
COPY src/rosobot_t5_navigation/ src/rosobot_t5_navigation/
RUN source /opt/ros/humble/setup.bash \
    && colcon build --packages-select rosobot_t5_navigation --merge-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

FROM solution_base

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    MUJOCO_GL=disable \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1

COPY --from=interfaces /opt/unitree_ws/install /opt/unitree_ws/install
COPY --from=t5_navigation /opt/t5_ws/install /opt/t5_ws/install
WORKDIR /opt/go1
COPY safety_checks.py collision_checks.py safety_block.py ping.json ./
COPY go1_policy.py policy.npz t3_controller.py ./
COPY model/ /opt/go1/model/
COPY odom_node.py /opt/go1/odom_node.py
COPY src/ /opt/go1/src/
COPY --chmod=0755 entrypoint.sh /entrypoint.sh

USER participant
RUN source /opt/ros/humble/setup.bash \
    && source /opt/unitree_ws/install/local_setup.bash \
    && python3 -c 'import mujoco; from unitree_go.msg import LowCmd; from collision_checks import CollisionChecker; checker = CollisionChecker("/opt/go1/model"); assert mujoco.__version__ == "3.3.7" and len(LowCmd().motor_cmd) == 20 and checker.pose_is_clear(checker.home_target)'

RUN source /opt/ros/humble/setup.bash \
    && python3 -c 'import ast, rclpy, tf2_ros, cv2; from scipy.spatial import cKDTree; from nav_msgs.msg import Odometry; ast.parse(open("/opt/go1/odom_node.py").read()); ast.parse(open("/opt/go1/src/aruco_node.py").read())'

ENTRYPOINT ["/entrypoint.sh"]
