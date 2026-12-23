# Maze robot: from a real robot to a ROS 2 simulation

A small robot that finds its way out of a maze using four ultrasonic sensors. This repo contains a Gazebo simulation built from the CAD of the real robot, and firmware for its ESP32. Both use **the same decision code**.

| Real robot | CAD (SolidWorks) | Simulation (Gazebo) |
|---|---|---|
| ![Real robot](docs/images/real-robot.jpg) | ![CAD](docs/images/cad.jpg) | ![Simulation](docs/images/simulation.jpg) |

## Project status

| Part | Status |
|---|---|
| Real robot | Works. Built and tested by a team of three |
| Maze logic | Tested on a PC with 200 random mazes |
| Simulation | Tested in Gazebo Harmonic with ROS 2 Jazzy |
| ESP32 firmware in this repo | Compiles. Next step: calibrate it on the robot |

## Results

**Gazebo**, two runs in each of the three included mazes:

| Maze | Solved | Time | Distance | Wall contacts |
|---|---|---|---|---|
| maze1 | 2 / 2 | 37.5 s, 41.5 s | 4.6 m, 5.2 m | 0 |
| maze2 | 2 / 2 | 84.2 s, 88.5 s | 9.8 m, 10.0 m | 0 |
| maze3 | 2 / 2 | 63.5 s, 64.4 s | 7.6 m, 7.8 m | 0 |

The time includes about 3 s outside the maze, which the robot needs to be sure that it is out.

**Fast 2D test**, on 200 new random mazes plus the three above:

| Simulated robot | Solved without touching a wall |
|---|---|
| Normal | 203 / 203 |
| Turns 6 % too little, slower motors | 203 / 203 |
| Turns 6 % too much, later sensor readings | 203 / 203 |

## How it works

The robot follows the **right-hand rule**: keep your right hand on the wall and keep walking. If all the walls are connected, you reach the exit.

```mermaid
stateDiagram-v2
    [*] --> FOLLOW_WALL
    FOLLOW_WALL --> ENTER_OPENING: opening on the right
    ENTER_OPENING --> TURN_RIGHT: middle of the junction
    TURN_RIGHT --> LEAVE_CORNER: 90 degrees done
    LEAVE_CORNER --> FOLLOW_WALL: in the new corridor
    FOLLOW_WALL --> TURN_LEFT: wall in front
    TURN_LEFT --> FOLLOW_WALL: 90 degrees done
    FOLLOW_WALL --> FINISHED: open space for 3 s
```

If the robot gets too close to a wall in front, it also backs up before turning. In a corridor, a **PD controller** keeps it in the middle: P corrects the distance to the wall, and D slows the correction down to avoid zigzags.

```mermaid
flowchart LR
    L[maze_logic.h] --> N[ROS 2 node] --> G[Gazebo robot]
    L --> E[ESP32 firmware] --> R[Real robot]
```

## What went wrong first

1. **Curved right turns.** The first version turned right in a curve. In Gazebo it touched walls and got stuck in maze3. Now it drives to the middle of the junction and spins on the spot.
2. **A test that was too easy.** The 2D test passed while Gazebo failed, because it checked only a few points of the robot and missed thin wall ends. Now it checks the whole shape.
3. **Misleading distances.** An ultrasonic sensor sees a 30 degree cone, so in a junction it measures wall ends at an angle. The robot now ignores far walls and sudden jumps.

## The robot

| Part | Value | Source |
|---|---|---|
| Body | 150 x 150 x 100 mm | CAD |
| Wheels | 2 driven, 68 mm diameter, 176 mm apart | CAD |
| Support | 2 ball casters | CAD |
| Motors | JGA25-370, 12 V, 350 rpm | CAD |
| Motor driver | L298N | CAD |
| Sensors | 4 x HC-SR04: front, back, left, right | Real robot |
| Controller | ESP32 | Real robot |
| Mass | 1.1 kg | Estimate |

## Run the simulation

You need Ubuntu 24.04, ROS 2 Jazzy, `ros-jazzy-ros-gz` and `python3-colcon-common-extensions`.

```bash
mkdir -p ~/maze_ws/src && cd ~/maze_ws/src
git clone https://github.com/mouheb-labs/maze-robot-ros2.git
cd ~/maze_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch maze_robot_sim maze.launch.py maze:=maze2
```

To measure a run, start this in a second terminal:

```bash
ros2 run maze_robot_sim evaluate.py
```

To make a new maze, from `ros2/maze_robot_sim`:

```bash
python3 scripts/make_maze.py 5 42 > maze/my_maze.txt
python3 scripts/make_world.py maze/my_maze.txt > worlds/my_maze.sdf
```

## Use the ESP32 firmware

Open `firmware/maze_robot_esp32/maze_robot_esp32.ino` in the Arduino IDE. Before uploading:

1. **Check the pins** at the top of the file against your wiring.
2. **Protect the ESP32:** the HC-SR04 ECHO pin gives 5 V, so it needs a voltage divider.
3. **Measure** `MAX_WHEEL_SPEED` and `MIN_PWM` on your robot. Without them the turns will not be 90 degrees.

Place the robot with a wall on its right and press the BOOT button.

## Limits

- The robot has no encoders or gyroscope in this version, so it turns by time.
- It assumes 0.40 m wide corridors and right-angle corners.
- The right-hand rule does not find the shortest path, and it can fail if some walls are not connected to the others.

## Next steps

- [ ] Calibrate this firmware on the real robot
- [ ] Add wheel encoders or a gyroscope for exact turns
- [ ] Remember the maze and drive the shortest path on a second run

## Credits

The real robot was made by a team of three students:

- **Mechanical (one teammate):** the CAD design.
- **Electrical (a teammate and me):** the wiring, programming and testing of the real robot.

The code in this repo was generated with an AI assistant (Claude), which also helped me write this README.
