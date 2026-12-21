FROM ros:jazzy-ros-base

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PYTHONPATH=/app/backend \
    ASSETS_DIR=/app/assets \
    WEB_UI_DIR=/app/web-ui

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros2bag \
      ros-jazzy-rosbag2-storage-default-plugins \
      ros-jazzy-rclpy \
      ros-jazzy-sensor-msgs \
      ros-jazzy-cv-bridge \
      ros-jazzy-rmw-cyclonedds-cpp \
      ros-jazzy-ffmpeg-image-transport \
      nlohmann-json3-dev \
      python3-colcon-common-extensions \
      build-essential \
      ffmpeg \
      python3-opencv \
      python3-venv \
      python3-yaml \
      python3-pytest \
      python3-httpx \
    && rm -rf /var/lib/apt/lists/*

COPY ros/ /opt/benchmark_ws/src/
RUN . /opt/ros/jazzy/setup.sh && cd /opt/benchmark_ws && \
    colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && \
    rm -rf build log

# Keep Ubuntu's NumPy 1.x ABI for cv_bridge and OpenCV, and isolate pip from apt.
COPY backend/requirements.txt /tmp/requirements.txt
RUN python3 -m venv --system-site-packages /opt/benchmark-venv \
    && /opt/benchmark-venv/bin/python -m pip install --no-cache-dir \
        'numpy<2' -r /tmp/requirements.txt
ENV PATH="/opt/benchmark-venv/bin:${PATH}"

WORKDIR /app
COPY backend/ /app/backend/
COPY web-ui/ /app/web-ui/
COPY tests/ /app/tests/
COPY pytest.ini /app/pytest.ini
COPY docker/entrypoint.sh /app/docker/entrypoint.sh
RUN chmod +x /app/docker/entrypoint.sh && mkdir -p /app/assets

EXPOSE 8000
ENTRYPOINT ["/app/docker/entrypoint.sh"]
CMD ["python3", "-m", "uvicorn", "benchmark.app:app", "--host", "127.0.0.1", "--port", "8000"]
