# MUSUBI

**Motion Understanding System for Universal Robot Instruction**

> Discovers. Understands. Executes. Entirely on-device.

MUSUBI is an on-device SLM (Small Language Model) fine-tuned for ROS2 Humble.
It automatically discovers your robot's full topology at install time and translates
natural language commands into executable motion plans — with no cloud, no internet,
and no GPU server required.

---

## ⚠️ Compatibility

| Item      | Requirement               |
| --------- | ------------------------- |
| ROS2      | **Humble Hawksbill only** |
| OS        | Ubuntu 22.04              |
| llama.cpp | Latest                    |
| Model     | musubi-7b-q4km.gguf       |

> **MUSUBI currently supports ROS2 Humble only.**
> Other distributions (Jazzy, Iron, Rolling) are not tested and may not work.

---

## ⚠️ Current Limitations (v1)

- **Navigation targets are semantic-location based only.**
  MUSUBI v1 uses a pre-defined semantic map (e.g. `kitchen`, `table_a`, `fridge`).
  Dynamic object detection via camera (YOLO + depth) is **not yet supported**.
- Pick & place steps are parsed and logged, but hardware execution is not yet implemented.
- Diagnostic responses are informational only — no automated recovery.
- **All testing has been done on UTM Ubuntu 22.04 (ROS2 Humble) with a simulated environment.**
  Real robot hardware (Jetson Orin NX, physical robots) testing is planned but not yet conducted.

---

## Architecture

```
User (Korean / English / Japanese)
        ↓
/musubi/query  [std_msgs/String]
        ↓
musubi_nlp_node  ──── HTTP ────▶  llama-server (GGUF, on-device)
        ↓
/musubi/response  [std_msgs/String]
        ↓
musubi_executor_node
        ↓
┌─────────────────────────────────────┐
│  task_planning/navigation           │
│    → NavigateToPose (Nav2 action)   │
│                                     │
│  task_planning/pick_and_place       │
│    → navigate steps only (v1)       │
│                                     │
│  param_tuning                       │
│    → ros2 param set                 │
│                                     │
│  diagnostic                         │
│    → log only (v1)                  │
│                                     │
│  error                              │
│    → reason log                     │
└─────────────────────────────────────┘
```

---

## Nodes

### musubi_scan

Scans the full ROS2 topology and saves it to `~/.musubi/robot.yaml`.

```bash
ros2 run musubi musubi_scan
```

Discovers:

- All topics with types, publishers, subscribers
- All nodes and actions
- Nav2 tunable parameters
- Robot capabilities (navigation, slam_mapping, sensor_perception, etc.)
- Robot type inference (turtlebot3, unitree_g1, spot, fetch)

---

### musubi_nlp

Receives natural language queries and returns structured JSON task plans
via llama-server HTTP API.

```bash
ros2 run musubi musubi_nlp \
  --ros-args -p server_url:=http://localhost:8080
```

Parameters:

- `server_url` (default: `http://127.0.0.1:8080`) — llama-server endpoint

Subscriptions:

- `/musubi/query` [std_msgs/String] — natural language input

Publications:

- `/musubi/response` [std_msgs/String] — JSON task plan

---

### musubi_executor

Parses JSON task plans from `/musubi/response` and executes them.

```bash
ros2 run musubi musubi_executor
```

Subscriptions:

- `/musubi/response` [std_msgs/String] — JSON task plan

Publications:

- `/musubi/status` [std_msgs/String] — execution result

---

## Supported Task Types

### navigation

```json
{
  "type": "task_planning",
  "intent": "navigation",
  "steps": [{ "action": "navigate", "target": "kitchen" }]
}
```

### pick_and_place (navigation steps only in v1)

```json
{
  "type": "task_planning",
  "intent": "pick_and_place",
  "steps": [
    { "action": "navigate", "target": "fridge" },
    { "action": "pick", "target": "plastic_bottle" },
    { "action": "navigate", "target": "table_a" },
    { "action": "place", "target": "plastic_bottle" }
  ]
}
```

### param_tuning

```json
{
  "type": "param_tuning",
  "reasoning": "Reducing max velocity because robot moves too fast.",
  "param_changes": [
    {
      "node": "controller_server",
      "param": "FollowPath.max_vel_x",
      "old_value": 0.5,
      "new_value": 0.2
    }
  ]
}
```

### diagnostic

```json
{
  "type": "diagnostic",
  "symptom": "Robot oscillates near goal position",
  "probable_cause": "xy_goal_tolerance is too small",
  "solution_steps": ["Increase FollowPath.xy_goal_tolerance"],
  "param_changes": []
}
```

---

## Semantic Locations (v1)

> **v1 uses a static semantic map only.**
> Dynamic location detection via YOLO + depth camera is planned for v2.

| Name     | x   | y    |
| -------- | --- | ---- |
| kitchen  | 1.2 | 0.8  |
| table_a  | 3.1 | 1.5  |
| table_b  | 3.1 | -1.5 |
| fridge   | 0.5 | 2.3  |
| shelf    | 4.0 | 0.8  |
| entrance | 0.0 | 0.0  |
| living   | 2.5 | -0.5 |

---

## Quick Start

### 1. Download MUSUBI model

```bash
# Coming soon: huggingface.co/mannsub/musubi-7b
```

### 2. Start llama-server

```bash
# macOS (Metal)
./llama-server \
  -m musubi-7b-q4km.gguf \
  --host 0.0.0.0 \
  --port 8080 \
  --n-gpu-layers 99 \
  --ctx-size 512

# Jetson Orin NX (CUDA) — planned, not yet tested
./llama-server \
  -m musubi-7b-q4km.gguf \
  --host 0.0.0.0 \
  --port 8080 \
  --n-gpu-layers 32 \
  --ctx-size 512
```

### 3. Build MUSUBI

```bash
cd ~/musubi_ws
colcon build --packages-select musubi
source install/setup.bash
```

### 4. Scan robot topology

```bash
ros2 run musubi musubi_scan
cat ~/.musubi/robot.yaml
```

### 5. Run MUSUBI

```bash
# Terminal 1 — NLP node
ros2 run musubi musubi_nlp \
  --ros-args -p server_url:=http://localhost:8080

# Terminal 2 — Executor node
ros2 run musubi musubi_executor

# Terminal 3 — Send query
ros2 topic pub --once /musubi/query std_msgs/msg/String \
  "data: 'Go to the kitchen'"
```

---

## Model Details

| Item        | Value                                          |
| ----------- | ---------------------------------------------- |
| Base model  | Qwen2.5-7B-Instruct                            |
| Fine-tuning | QLoRA (MLX)                                    |
| Format      | GGUF Q4_K_M                                    |
| Size        | 4.4GB                                          |
| Val loss    | 0.324                                          |
| Inference   | ~28 tok/s (Metal) / ~12 tok/s (Jetson Orin NX) |
| Languages   | Korean, English, Japanese                      |
| ROS2        | **Humble only**                                |

---

## Training Pipeline

```
1. Topology scan      → robot.yaml (musubi_scan)
2. Data generation    → 135 samples (Qwen2.5-7B local)
3. Fine-tuning        → MLX QLoRA (Apple M5 32GB)
4. GGUF conversion    → llama.cpp Q4_K_M
5. Deployment         → llama-server + ROS2 nodes
```

---

## Dependencies

```
ROS2 Humble
  - rclcpp
  - rclcpp_action
  - std_msgs
  - nav2_msgs
  - geometry_msgs

System
  - libcurl4-openssl-dev
  - nlohmann-json3-dev

External
  - llama.cpp (llama-server)
  - MUSUBI GGUF model
```

---

## Roadmap

- [x] v1: Topology scanner
- [x] v1: Synthetic data generation (135 samples)
- [x] v1: MLX QLoRA fine-tuning
- [x] v1: GGUF conversion + llama-server
- [x] v1: ROS2 NLP node
- [x] v1: ROS2 Executor node (navigation + param_tuning)
- [ ] v2: YOLO + depth camera dynamic object detection
- [ ] v2: Pick & place hardware execution
- [ ] v2: Continuous learning from real usage logs
- [ ] v2: Jetson Orin NX deployment guide
- [ ] v3: Multi-robot support
