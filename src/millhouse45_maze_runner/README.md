# millhouse45_maze_runner (Final)

Brian Huntley, Ankit Mehta (Millhouse - 45)

The robot follows the signs through the maze. One node, `maze_runner`, runs a state machine on the lidar and odom,
and reads signs with our Lab 6 KNN classifier (`sign_features.py`, `knn.py`, `model/sign_knn.npz`, copied from `lab6/`).
No map and no Nav2. Everything runs on the robot.

## State machine

```
WAIT     --(scan, odom, camera arrived)--> ALIGN (wall close) or CLASSIFY
DRIVE    --(front <= stop_dist)--> ALIGN
ALIGN    --(square to the wall and at stop_dist, or 4 s timeout)--> CLASSIFY
CLASSIFY --(goal, at wall)--> DONE (stop + beep)
CLASSIFY --(left / right / stop / do not enter, at wall)--> TURN (+90 / -90 / 180) --> DRIVE, or ALIGN if a wall is right there
CLASSIFY --(any sign, wall far away)--> DRIVE (read it again up close)
CLASSIFY --(empty wall, after ALIGN)--> TURN +-peek_angle --> CLASSIFY   (more open side first, then the other)
CLASSIFY --(empty wall, peeks used up)--> TURN +90 --> CLASSIFY   (after 4 empty looks: turn to the most open side and drive)
```

- DRIVE holds the heading from odom and nudges toward the corridor middle when both side walls are closer than 0.6 m.
- ALIGN compares the lidar at +25 and -25 deg: equal means we face the wall straight on. The heading we hold is reset there, so odom drift does not build up.
- CLASSIFY waits `settle_time`, runs `votes` camera frames through the KNN and takes the majority. If fewer than `min_agree` agree, it reads again (2 times max).
- Peek: when an alley is narrower than the wall at its end, the sign can sit off to one side and fall out of
  the camera view. So an empty reading after ALIGN turns `peek_angle` to the more open side, reads, then to the
  other side. A sign found while peeking is acted on from the squared-up heading (left = 90 deg left of the wall).
- Every state switch is printed with the reason. The votes are printed too.

## Parameters

| Name | Default | Meaning |
|---|---|---|
| `stop_dist` | 0.40 | m, lidar to the front wall where we stop and read. Tune so the sign looks like the training photos |
| `wall_dist` | 0.70 | m, front closer than this counts as "at a wall" |
| `drive_speed` | 0.15 | m/s |
| `turn_speed` | 0.6 | rad/s |
| `votes` / `min_agree` | 7 / 4 | frames per reading / frames that must agree |
| `settle_time` | 0.6 | s, wait after stopping before reading |
| `peek_angle` | 40 | deg, how far to turn to each side to look for an off-center sign |
| `camera_topic` | `/image_raw/compressed` | |

Gains live as constants at the top of `maze_runner.py`.

## Run it

Build on the robot (`colcon build --symlink-install --packages-select millhouse45_maze_runner`), then on the robot:

```bash
ros2 launch turtlebot3_bringup robot.launch.py                   # terminal 1
ros2 launch turtlebot3_bringup camera_robot.launch.py            # terminal 2 (camera, as in Labs 2/3)
ros2 launch millhouse45_maze_runner maze_runner.launch.py        # terminal 3
ros2 launch millhouse45_maze_runner maze_runner.launch.py stop_dist:=0.45   # with a different stop distance
```

Other parameters: `ros2 run millhouse45_maze_runner maze_runner.py --ros-args -p votes:=9`

Classifier check from the laptop (needs a screen): `ros2 run millhouse45_maze_runner view_sign.py`.
It shows the live label and box. Keys 0-5 save the frame with that label into `./captures`
(Lab 6 `labels.txt` format), so `lab6/train.py` can retrain with photos taken in the real maze.
