# Progressive Robotics – Technical Assignment

This repository contains my solution for the Progressive Robotics
**Robotics Software Engineer Technical Assessment**.

Development is done inside a Docker container running **ROS 2 Humble**
on Ubuntu 22.04. All ROS 2 packages live under the `src/` directory and
are built with `colcon`.

---

## Repository Layout (Step 1)

```text
.
├── Dockerfile             # Ubuntu 22.04 + ROS 2 Humble dev container
├── docker-compose.yml     # docker compose setup for the dev container
├── README.md              # This file
└── src/                   # ROS 2 workspace source packages
    └── .gitkeep
```

---

## Step 1 – Development Environment with Docker

This step sets up a Docker-based ROS 2 Humble environment with the
dependencies required for the rest of the assignment:

- Base image: `ubuntu:22.04`
- ROS 2: `ros-humble-desktop`
- Linear algebra: Eigen (`libeigen3-dev`)
- YAML library: yaml-cpp (`libyaml-cpp-dev`)
- Visualization: rviz_visual_tools (`ros-humble-rviz-visual-tools`)
- Build tools: `colcon`, `cmake`, `build-essential`, `git`

The ROS 2 environment is automatically sourced in `/root/.bashrc`, so
`ros2` commands are available as soon as you open a shell in the
container.

### Prerequisites (host)

- Docker
- Docker Compose v2 (the `docker compose` command)

### Build the Docker image

From the repository root (`progressive_robotics_assignment`):

```bash
docker compose build
```

This command:

- Uses the `Dockerfile` in the root directory.
- Installs ROS 2 Humble and the required libraries.
- Prepares a development image for the rest of the assignment.

### Start the development container

Run:

```bash
docker compose up -d
```

This:

- Starts a container named `ros2_humble_dev`.
- Mounts the local `./src` directory into `/ros2_ws/src` inside the container.
- Keeps the container running with an interactive TTY.

You can check it is running with:

```bash
docker ps
```

You should see a container called `ros2_humble_dev`.

### Open a shell inside the container

To work inside the ROS 2 environment:

```bash
docker exec -it ros2_humble_dev bash
```

Inside the container, you can verify ROS 2 is available:

```bash
ros2 --help
echo $ROS_DISTRO   # should print "humble"
ls /ros2_ws/src    # shows the mounted src directory from the host
```

When you are done, exit the container shell with:

```bash
exit
```

To stop and remove the container and associated network:

```bash
docker compose down
```

---

## Notes on AI Assistance

For transparency: I used ChatGPT to help set up the Docker-based ROS 2
environment (Dockerfile, docker-compose.yml and this Step 1 section of
the README). I have reviewed and understand each command and can
modify/debug the environment during the live interview.
