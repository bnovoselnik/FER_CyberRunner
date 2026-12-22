Manual Control
=====

Drive the ball through the labyrinth with the keyboard, on the robot or in the simulation.

## In the simulation

    source /opt/ros/jazzy/setup.bash
    source ~/cyberrunner_ws/install/setup.bash
    ros2 run cyberrunner_dreamer manual --sim

A window shows the simulated labyrinth from above, with the delays and noise of the real robot (`--ideal` turns them off). When the ball falls into a hole, a new one appears at the start.

## On the robot

1. Turn on the motors and level the board roughly by hand. The estimator needs to see all markers when it starts.
2. Start the camera, the state estimation, the servos and the manual control:

        ros2 launch cyberrunner_dreamer manual_launch.xml

    Once the camera is localized (about 3 seconds), the board moves to level.

3. Put the ball on the board, click the window and steer. Press Ctrl+C in the terminal to stop everything and turn the motors off. Closing the window only stops the steering.

The launch file takes the arguments `side`, `ball_speed`, `auto_speed`, `max_tilt`, `log`, `video_dev` and `servo_dev`, e.g. `side:=left ball_speed:=3.0`.

## Keys

| Key | Action |
| --- | --- |
| Arrows or WASD | Roll the ball that way. Without a key, it brakes and stays where it is. |
| `+` / `-` | Faster / slower: the ball's speed (1 to 12 cm/s, default 2) or, without the assist, the maximum tilt (0.5° to 5°, default 1.5°) |
| `P` | Solve the maze by itself, from where the ball is / stop. Any arrow key takes over. |
| `T` | Turn the assist off / on. Without it, the keys set the tilt of the board. |
| `R` | Put the ball back at the start (simulation only) |
| `Esc` or `Q` | Quit |

"Up" is up in the camera image. If you sit at another side of the image, give it with `--side` (`side:=` for the launch file): `bottom` (default), `right`, `top` or `left`.

The gauge in the window shows the wanted tilt (ring) and the measured one (dot).

## Solving the maze with a PD controller

Press `P`. The program holds the ball where it is until it has been still for a second, then drives it along the path to the goal at 2 cm/s (`+` / `-` or `auto_speed:=`), slower in bends. It rounds the path's corners and moves it up to 3 mm away from holes that are close. A PD controller on the ball's position, with a small integral part for a board that isn't quite level, keeps the ball at a point that moves along the path (`PathFollower` in `manual_control.py`). If the ball falls into a hole, put it back anywhere on the path. `log:=/path/to/file.csv` records every frame.

On the robot, it also deals with:

- **Friction.** The ball needs a tilt of about 0.5° to keep rolling, but 1° to 2° or more to start. When it is stuck, the board gives it short kicks, each a little stronger than the one before.
- **An uneven board.** In places the board pulls the ball as if it were tilted by 0.7° to 2° more. `data/board_slopes.npz` holds these slopes, measured from recorded runs of our board on 2026-12-22. For another board, delete the file and rebuild the package.

The first complete run on the robot, on 2026-12-22, took 174 s. With these settings, 2 of the first 3 runs reached the goal; in the third, the ball fell into a hole.

## How it works

1. The assist turns the keys into a target tilt. The keys set the ball's speed; the tilt makes the ball follow it, using the ball's position from the state estimator. Without a ball the board stays level. It does not know about walls and holes: steering is up to you.
2. The tilt controller turns the target tilt into motor speeds. It uses the board angles from the state estimator only to correct slow drift. If they are missing for more than 0.1 s, the board moves to level using the motors' encoders, and after 1 s the motors hold their position. The board swings on its elastic cords at 5 to 7 Hz, so each movement is split into two parts whose swings cancel each other.
3. The Dynamixel node makes the motors follow the speeds (topic `cyberrunner_dynamixel/servo_velocity`), using their own encoders about 170 times per second. This overcomes their friction much more smoothly than setting currents from the camera images. The current is limited to 65 mA, because the cords slip at higher currents.

To add another input device, such as a joystick, write a class with a `read()` method like `KeyboardInput` in `manual_control.py`. It returns the wanted direction as two numbers from -1 to 1.
