FROM ros:jazzy-ros-base
COPY --from=node:24-bookworm-slim /usr/local/bin/node /usr/local/bin/node
RUN apt-get update && apt-get install -y --no-install-recommends python3-venv ros-jazzy-std-msgs \
    && python3 -m venv --system-site-packages /opt/fixture \
    && /opt/fixture/bin/pip install --no-cache-dir paho-mqtt==2.1.0 \
    && rm -rf /var/lib/apt/lists/*
ENV PATH="/opt/fixture/bin:${PATH}"
WORKDIR /project
COPY run.mjs fixture.mjs transport.py case.json ./
COPY fleet.mjs verify-report.mjs ./
COPY src/ ./src/
COPY simulators/ ./simulators/
COPY scenarios/ ./scenarios/
COPY examples/ ./examples/
COPY assets/ ./assets/
CMD ["node", "run.mjs", "transport"]
