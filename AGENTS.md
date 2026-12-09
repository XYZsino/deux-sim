# Repository Guidelines

## Project Structure

The DEUX café simulator uses one physics state for the browser GUI and ROS 2. Start with `scene.py` for scene assembly and `order.json` for initial placement. Navigation, picking, and placing live in `cafe_navigation.py`, `pick_tools.py`, and `place_tools.py`. Robot models and calibration inputs live under `assets/` and `ref/`.

The local live server is in `robosimstudio_real2sim_agent/`. The ROS 2 Jazzy bridge and custom interfaces are in `ros2/`. Recorded control trajectories live in `skills/`, and GUI replay inputs live in `layouts/`. The simulator writes generated URDFs, sockets, and logs to `run/`.

## Setup and Local Development

Run these commands from the repository root on Linux.

- `uv venv --python 3.12` creates the local Python environment.
- `uv pip install -r requirements.txt` installs the pinned physics dependencies.
- `./ctl up --port 8922` starts the GUI at `http://localhost:8922`. Use `./ctl quit` to stop it.
- `./ros2/start` starts the bridge using Docker. Run it in a second terminal after starting the GUI. See `ros2/README.md` for topics, services, and plan submission examples.

## Coding Style

Use four-space indentation in Python, `snake_case` for functions and modules, and `PascalCase` for classes. Keep ROS message and service names consistent with the definitions under `ros2/src/`.

## Testing

Use standalone Python assertions and follow the existing `check_*.py` naming pattern. Run the check that exercises the behavior you changed.

- `.venv/bin/python check_skills.py` verifies the 400 packaged demonstrations and 24 layout replays, including joint dimensions and trajectory data.
- `PYTHONPATH=.:ros2 .venv/bin/python tests/check_plan_executor.py` checks plan submission, sequencing, failures, and handoffs using a simulated session.

## Commits and Pull Requests

Follow the history’s lowercase scope and imperative subject, for example `sim: pin the physics dependencies and verify packaged trajectories`. Use `ros2:` for bridge changes. In a pull request, describe the behavior change and list the checks you ran. For GUI changes, include the layout and action a reviewer can use to reproduce the result.
