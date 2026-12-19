FROM ros:jazzy-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update -qq && apt-get install -y --no-install-recommends python3-pip python3-colcon-common-extensions libgl1 libglib2.0-0t64 && rm -rf /var/lib/apt/lists/*
COPY requirements.txt /tmp/requirements.txt
RUN python3 -m pip install --no-cache-dir --target /opt/vision-deps -r /tmp/requirements.txt
ENV PYTHONPATH="/opt/vision-deps"
WORKDIR /ws
COPY . /ws/src/vision_grasp/
RUN . /opt/ros/jazzy/setup.sh && colcon build --packages-select vision_grasp
CMD ["bash", "-c", "source install/setup.bash && python3 src/vision_grasp/check_commission_ros.py"]
