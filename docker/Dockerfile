FROM stereolabs/zed:5.2-devel-cuda13.0-ubuntu22.04

LABEL maintainer="Clemente Donoso <clemente.donosok@gmail.com>"
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

###### Install ROS2
RUN apt-get update && apt-get upgrade -y && apt-get install -y \
    curl \
    gnupg2 \
    lsb-release

RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
RUN echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null
RUN apt-get update && apt-get upgrade -y
RUN apt install ros-${ROS_DISTRO}-desktop-full -y
RUN apt install ros-dev-tools -y
RUN rosdep init && rosdep update

###### Install python packages
RUN apt-get install -y \
    python-is-python3 \
    python3-pip

RUN pip install opencv-python
RUN pip install --upgrade numpy==1.24.3
RUN pip install matplotlib==3.6.0
RUN pip install \
    pandas \
    open3d
    
###### Install package dependencies
RUN apt-get install -y \
    git \
    libpcl-dev \
    terminator \
    nlohmann-json3-dev

###### Install ros dependencies
RUN apt-get install -y \
    ros-${ROS_DISTRO}-pcl-ros \
    ros-${ROS_DISTRO}-pcl-conversions \
    ros-${ROS_DISTRO}-cv-bridge \
    ros-${ROS_DISTRO}-velodyne

###### Build the workspace
RUN mkdir -p /ros2_ws/src
WORKDIR /ros2_ws/src

RUN git clone --branch "master" --single-branch https://github.com/stereolabs/zed-ros2-wrapper.git && \
    git clone --branch "master" --single-branch https://github.com/stereolabs/zed-ros2-examples.git

WORKDIR /ros2_ws

RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    rosdep update && \
    rosdep install \
      --from-paths src \
      --ignore-src \
      -r \
      -y \
      --skip-keys scout_description

RUN apt-get update && apt-get install -y \
    ros-${ROS_DISTRO}-ament-cmake-auto

RUN /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && \
    colcon build \
      --symlink-install \
      --packages-up-to zed_wrapper zed_components zed_ros2 \
      --cmake-args -DCMAKE_BUILD_TYPE=Release"
    
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc
###### Source the workspace
RUN echo "source /ros2_ws/install/setup.bash" >> ~/.bashrc