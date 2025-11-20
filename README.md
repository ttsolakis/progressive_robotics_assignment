# Progressive Robotics – Technical Assignment

This repository contains my solution for the Progressive Robotics
**Robotics Software Engineer Technical Assessment**.

Development is done inside a Docker container running **ROS 2 Humble**
on Ubuntu 22.04. All ROS 2 packages live under the `src/` directory and
are built with `colcon`.

---

## Repository Layout

```text
.
├── Dockerfile             # Ubuntu 22.04 + ROS 2 Humble dev container
├── docker-compose.yml     # docker compose setup for the dev container
├── README.md              # This file
└── src/                   # ROS 2 workspace source packages
    ├── linear_algebra_service/   # Service definition package (SolveLeastSquares.srv)
    ├── linear_algebra_nodes/     # Client & server nodes using Eigen + yaml-cpp
    ├── ur20_description/         # UR20 description package
    └── ur20_display/             # Display UR20 in RVIZ with state publisher node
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

## Step 2 – Linear Algebra ROS 2 Service (C++)

Step 2 implements a ROS 2 service and two C++ nodes:

- **`linear_algebra_service`** – defines the service interface
  `SolveLeastSquares.srv`.
- **`linear_algebra_nodes`** – contains:
  - a **server node** (`linear_algebra_server`) that solves a least-squares
    problem, applies a random 3D transform, and returns the transformed
    solution, and
  - a **client node** (`linear_algebra_client`) that reads input from YAML,
    calls the service, inverts the transform, and publishes the recovered
    solution.

### 2.1 Service definition (`linear_algebra_service`)

The package `linear_algebra_service` defines a single service:

```text
SolveLeastSquares.srv
```

**Request**

- `geometry_msgs/Vector3[] a_rows`  
  M rows of matrix \(A\) (size M × 3), each as a Vector3 `(a_i1, a_i2, a_i3)`.
- `float64[] b`  
  Vector \(b\) of size M, matching the number of rows of \(A\).

This encodes an overdetermined system:

\[ A \in \mathbb{R}^{M \times 3}, \quad b \in \mathbb{R}^M, \quad M \ge 3. \]

**Response**

- `geometry_msgs/Vector3 x_transformed`  
  The transformed solution \(x' = R' x + d'\).
- `geometry_msgs/Vector3[] r_rows`  
  Three rows of the 3×3 rotation matrix \(R'\) (array size is 3).
- `geometry_msgs/Vector3 d`  
  Displacement vector \(d'\).

### 2.2 Node behavior (`linear_algebra_nodes`)

#### Client node – `linear_algebra_client`

1. On startup, it loads an M×3 matrix `A` and an M×1 vector `b` from a YAML file:

   - Default location (inside the container):
     ```text
     /ros2_ws/install/share/linear_algebra_nodes/config/least_squares_input.yaml
     ```

   - This path can be overridden using the `config_file` parameter.

2. It sends a **SolveLeastSquares** request to the server:

   - `a_rows` is filled from the rows of `A`.
   - `b` is filled from the entries of the vector `b`.

3. When the response arrives, the client:

   - Rebuilds \(R'\) from the 3 row vectors.
   - Rebuilds \(d'\) and the transformed solution \(x'\).
   - Recovers the original least-squares solution \(x\) via:

     \[ x = R'^T (x' - d') \]

   - Publishes \(x\) to the topic:

     ```text
     least_squares_solution   (geometry_msgs/msg/Vector3)
     ```

#### Server node – `linear_algebra_server`

1. When a request is received, the server:

   - Constructs `A` (M×3) and `b` (M×1) from the request.
   - Checks that `M >= 3` and that `b.size() == M`.
   - Computes the rank of `A` using SVD.
  - If `rank(A) == 3`:
     - Solves the **plain least-squares problem**:

       \[
       \min_x \; \|A x - b\|_2^2
       \]

   - If `rank(A) < 3`:
     - Uses **Tikhonov regularization** with an adaptive diagonal matrix \(\Delta\):

       \[
       \min_x \; \|A x - b\|_2^2 + \|\Delta (x - c)\|_2^2,
       \]

       where:
       - \(\Delta = \mathrm{diag}(\delta_1, \delta_2, \delta_3)\),
       - each \(\delta_i\) is computed from the singular values \(\sigma_i\) of \(A\) as
         \(\delta_i = \bar{\delta} \, e^{-\alpha \sigma_i}\),
       - \(c = 0\) (simple ridge regression towards the zero vector; can be user-defined later).

       This is implemented as an augmented least-squares system:

       \[
       A_{\text{reg}} =
       \begin{bmatrix}
       A \\
       \Delta
       \end{bmatrix},
       \qquad
       b_{\text{reg}} =
       \begin{bmatrix}
       b \\
       \Delta c
       \end{bmatrix},
       \]

       and the server solves \(A_{\text{reg}} x \approx b_{\text{reg}}\) using QR.

2. From the solution \(x\), the server then:

   - Samples random roll–pitch–yaw angles in \([0, 2\pi]\).
   - Builds a 3D rotation matrix \(R' \in SO(3)\) as:

     \[ R' = R_z(	ext{yaw}) \, R_y(	ext{pitch}) \, R_x(	ext{roll}) \]

   - Samples a random displacement \(d' \in [-1, 1]^3\).
   - Computes:

     \[ x' = R' x + d' \]

   - Sends `x_transformed`, `r_rows` (rows of \(R'\)), and `d` back in the
     response.

3. In addition, the server:

   - Subscribes to the topic `least_squares_solution` (the client’s
     published \(x\)).
   - Maintains a worker thread that waits on a condition variable.
   - Each time a new message arrives on `least_squares_solution`, the
     subscriber callback:
     - Stores the latest \(x\),
     - Notifies the condition variable.
   - The worker thread wakes up, prints the received solution \(x\), and
     then waits again for future messages.

---

### 2.3 Building the packages inside the Docker container

From the **host** (repository root):

```bash
docker exec -it ros2_humble_dev bash
```

Inside the container:

```bash
cd /ros2_ws

# Optional: clean previous builds
rm -rf build install log

# Build all packages (service + nodes)
colcon build --merge-install
```

> Note: `--merge-install` places all install files under `/ros2_ws/install`.

After the build completes, source the ROS 2 underlay and workspace:

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

If, for any reason, the packages are not visible yet to `ros2`, you can
ensure the overlay is on the prefix path explicitly:

```bash
export AMENT_PREFIX_PATH=/ros2_ws/install:$AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=/ros2_ws/install:$CMAKE_PREFIX_PATH
```

You can confirm that the packages are visible with:

```bash
ros2 pkg list | grep linear
# Expected:
# linear_algebra_nodes
# linear_algebra_service
```

---

### 2.4 Running and verifying the linear algebra service

#### 1. Start the server node

In **Terminal 1** (host):

```bash
docker exec -it ros2_humble_dev bash
```

Inside the container:

```bash
cd /ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export AMENT_PREFIX_PATH=/ros2_ws/install:$AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=/ros2_ws/install:$CMAKE_PREFIX_PATH

ros2 run linear_algebra_nodes linear_algebra_server
```

You should see logs indicating the server has started and is waiting for
requests.

#### 2. Start the client node

In **Terminal 2** (host):

```bash
docker exec -it ros2_humble_dev bash
```

Inside the container:

```bash
cd /ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export AMENT_PREFIX_PATH=/ros2_ws/install:$AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=/ros2_ws/install:$CMAKE_PREFIX_PATH

ros2 run linear_algebra_nodes linear_algebra_client
```

Expected behavior:

- The client prints the loaded matrix `A` and vector `b` from the YAML
  file.
- The client sends a `SolveLeastSquares` request to the server.
- The server logs:
  - the received sizes of `A` and `b`,
  - the rank of `A`,
  - the computed least-squares solution \(x\),
  - the random yaw/pitch/roll, displacement, and transformed solution \(x'\).
- The client logs:
  - the received transformed solution \(x'\),
  - the recovered \(x\) after applying the inverse transform,
  - and confirmation that it published \(x\) to the topic
    `least_squares_solution`.
- The server’s worker thread logs each received \(x\) from the topic.

#### 3. Inspect the published topic (optional)

From another shell inside the container, you can inspect the topic:

```bash
ros2 topic echo /least_squares_solution
```

You should see the recovered \(x\) values published by the client.

You can also list the service and check its type:

```bash
ros2 service list | grep solve_least_squares
ros2 service type /solve_least_squares
```

---

## Step 3 – URDF Visualization and Robot State Control

Step 3 adds URDF-based visualization of the **UR20** robot with a simple
box gripper, plus a custom state publisher and RViz setup.

### 3.1 UR20 description as a git submodule

This workspace uses the official **Universal Robots ROS 2 description**
as a git submodule:

```text
src/ur20_description
```

which points to:

```text
https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git
```

This repository contains the `ur_description` ROS 2 package, including
URDFs and meshes for the **UR20** (and other UR robots).

#### Cloning this repository with the UR20 submodule

To clone this assignment *together with* the UR20 description, use:

```bash
git clone --recurse-submodules <your-fork-or-clone-url>.git progressive_robotics_assignment
cd progressive_robotics_assignment
```

If you have already cloned the repository **without** submodules, you
can fetch the UR20 description afterward with:

```bash
cd progressive_robotics_assignment
git submodule update --init --recursive
```

After this, you should see:

```bash
ls src
# linear_algebra_nodes  linear_algebra_service  ur20_description  ur20_display
```

Inside the Docker container, `colcon` will automatically detect and
build the `ur_description` package from the `ur20_description` submodule
as part of the workspace.

### 3.2 URDF with a simple box gripper (`ur20_display/urdf`)

The `ur20_display` package contains a URDF/Xacro that augments the
standard UR20 robot with a fixed box gripper:

- Files:
  - `src/ur20_display/urdf/ur20_with_gripper.urdf.xacro`
  - `src/ur20_display/urdf/ur20_with_gripper.urdf` (generated)

The Xacro:

- Instantiates the standard UR20 model from the `ur_description` package.
- Adds a **gripper link** with a box collision/visual geometry of size
  **0.3 × 0.4 × 0.2 m**.
- Connects this gripper link to the robot flange via a **fixed joint**.

This yields a UR20 model with a rigid tool attached at the flange, which
serves as the end-effector for visualization and transform checks.

### 3.3 `ur20_display` package overview

The `ur20_display` ROS 2 package provides:

- `CMakeLists.txt` and standard `package.xml` (C++ node, dependencies on
  `rclcpp`, `sensor_msgs`, `tf2_ros`, `Eigen3`, `rviz_visual_tools`,
  etc.).
- `src/ur20_display/src/ur20_state_publisher.cpp` – custom node for joint
  state publishing and TF checks.
- `src/ur20_display/launch/ur20_display.launch.py` – launch file.
- `src/ur20_display/rviz/ur20_display.rviz` – RViz configuration for the
  UR20 with gripper and marker overlays.

### 3.4 `ur20_state_publisher` node behavior

The `ur20_state_publisher` node is responsible for:

1. **Reading a joint configuration from parameters**

   - The launch file passes an initial joint configuration as a parameter
     to the node (e.g. a list of joint values).
   - On startup, the node reads this configuration from the parameter
     server and builds a `sensor_msgs/msg/JointState` message for the
     UR20 joints.
   - If the parameter is not provided, it falls back to a reasonable
     default configuration (e.g. all zeros).

2. **Publishing `sensor_msgs/msg/JointState`**

   - The node publishes the joint configuration on the standard
     `/joint_states` topic at a fixed rate.
   - This drives the standard `robot_state_publisher` node, which in
     turn publishes the full TF tree for the UR20 + gripper.

3. **TF listener and Eigen transforms**

   Using a `tf2_ros::Buffer` and `tf2_ros::TransformListener`, the node:

   - Queries the transform of the **gripper link relative to the elbow
     link**:

     - \(T_{\text{elbow}}^{\text{gripper}}\) (Tf_elbow_gripper).

   - Queries the transform of the **elbow link relative to the world
     frame**:

     - \(T_{\text{world}}^{\text{elbow}}\) (Tf_world_elbow).

   - Queries the transform of the **gripper link relative to the world
     frame**:

     - \(T_{\text{world}}^{\text{gripper}}\) (Tf_world_gripper).

   Each `geometry_msgs/msg/TransformStamped` is converted to
   `Eigen::Isometry3d`. The node then verifies the TF consistency via:

   \[
   T_{\text{world}}^{\text{elbow}} \cdot
   T_{\text{elbow}}^{\text{gripper}}
   \approx
   T_{\text{world}}^{\text{gripper}}
   \]

   and logs any discrepancy between the composed transform and the TF
   lookup for \(T_{\text{world}}^{\text{gripper}}\).

4. **RViz visualization using `rviz_visual_tools`**

   The node uses `rviz_visual_tools` to visualize the gripper pose:

   - Publishes an x–y–z oriented frame at the pose of
     \(T_{\text{world}}^{\text{gripper}}\).
   - Publishes a text label **"Tf_elbow_gripper"** at the same location.

   These markers can be visualized in RViz using the provided
   configuration.

> Note: any exact joint names and frame IDs are consistent with the
> UR20 URDF from `ur_description` plus the gripper link/joint introduced
> in `ur20_with_gripper.urdf.xacro`.

### 3.5 Launch file and RViz configuration

#### Launch file: `ur20_display/launch/ur20_display.launch.py`

The launch file:

1. **Loads the UR20 + gripper URDF**

   - Uses Xacro to process `ur20_with_gripper.urdf.xacro`.
   - Sets the resulting XML on the `robot_description` parameter.

2. **Starts `robot_state_publisher`**

   - Standard `robot_state_publisher` node is launched with the
     `robot_description` parameter from above.

3. **Starts the custom `ur20_state_publisher` node**

   - Launches the C++ node from the `ur20_display` package.
   - Passes an initial joint configuration as a node parameter.
   - The node publishes `/joint_states` and performs the TF/Eigen checks
     described above.

4. **Starts RViz2 with a preconfigured layout**

   - Launches `rviz2` using the configuration file:
     `src/ur20_display/rviz/ur20_display.rviz`.

#### RViz configuration: `ur20_display/rviz/ur20_display.rviz`

The RViz configuration is set up to:

- Use a fixed frame consistent with the UR20 world/base frame.
- Display the UR20 robot model from `robot_description`.
- Show the TF tree.
- Display markers published by `rviz_visual_tools` (axis at the gripper
  and text label).

If you capture a screenshot of the visualization, you can optionally
store it under a `docs/` folder (e.g. `docs/ur20_rviz.png`) and include
it in this README.

### 3.6 Building and running Step 3

#### 1. Build (inside the Docker container)

If you have already built the workspace for Step 2, you can simply
rebuild to include the new UR packages:

```bash
docker exec -it ros2_humble_dev bash

cd /ros2_ws
source /opt/ros/humble/setup.bash

# Build everything, including ur20_description and ur20_display
colcon build --merge-install

source install/local_setup.bash
export AMENT_PREFIX_PATH=/ros2_ws/install:$AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=/ros2_ws/install:$CMAKE_PREFIX_PATH
```
#### 2. Run the UR20 visualization

From a shell inside the container:

```bash
cd /ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export AMENT_PREFIX_PATH=/ros2_ws/install:$AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=/ros2_ws/install:$CMAKE_PREFIX_PATH

ros2 launch ur20_display ur20_display.launch.py
```

This will:

- Load the UR20 + box gripper URDF.
- Start `robot_state_publisher`.
- Start the `ur20_state_publisher` node (publishing `/joint_states`,
  performing TF checks, and publishing markers).
- Launch RViz2 with the `ur20_display.rviz` configuration.

You should see in RViz:

- The UR20 robot model with a box gripper attached at the flange.
- The TF tree for the robot.
- An axis frame and text label associated with the gripper pose.

#### 3. GUI from inside Docker

To allow RViz (running in the container) to display on your host, you
need to enable GUI/X11 forwarding for Docker (Linux host). The
`docker-compose.yml` file is configured for this; typically you will:

- Ensure your host `DISPLAY` variable is set.
- Allow local Docker containers to connect to your X server, e.g.:

  ```bash
  xhost +local:docker
  ```

For more details and platform-specific instructions, see the ROS Docker
GUI tutorial (linked in the assignment statement).

---

## Notes on AI Assistance

For transparency: I used ChatGPT to help set up the Docker-based ROS 2
environment, design the service/client architecture, implement the C++
nodes (including Eigen-based least-squares, random 3D transforms, and
the threading/condition-variable logic), and set up the UR20
URDF/gripper, state publisher node, and launch/RViz configuration. I
have reviewed and understand all code and commands and can modify or
debug them during the live interview.
