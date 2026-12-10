# so101-mcp

Talk to an SO-101 arm in plain language. Claude (Claude Code, e.g. on Fable) looks through the arm's cameras
and moves it through ROS 2, using [ros-mcp-server](https://github.com/robotmcp/ros-mcp-server). Works on a
MuJoCo simulation of the arm (cubes and a bowl on a table) and on the real follower arm.

```
 you ──"put the red cube in the bowl"──> Claude Code (operator/)
                                              │ MCP (stdio)
                                         ros-mcp-server  (uvx ros-mcp==3.1.2)
                                              │ websocket ws://127.0.0.1:9090
                                          rosbridge
                                              │ ROS 2 Lyrical (localhost only)
        ┌──────────────── so101 node (so101_mcp/arm_node.py) ─────────────────┐
        │ /so101/move_to, jog, gripper, named_pose, move_joints, stop, ...    │
        │ IK -> goal pose, RRT-Connect -> route around table + keep-out boxes │
        │ quintic timing, speed cap, blocked-joint detection                  │
        └──────────── sim (MuJoCo)  or  real (Feetech bus, 50 Hz) ────────────┘
  /cameras/wrist, /cameras/birdseye(_grid): JPEG topics Claude pulls with subscribe_once
```

## Try it (sim)

```bash
scripts/setup.sh                 # once: venv, SO-101 model, service types
scripts/run.sh selftest          # MuJoCo window: a scripted pick-and-place, no LLM (checks the sim works)
scripts/run.sh sim               # MuJoCo window + camera window + rosbridge. Leave it running, then:
cd operator && claude --model claude-opus-5-5
```

and type e.g. *"what's on the table?"*, *"put the red cube in the bowl"*, *"stack the blue cube on the green
one"*. The first time, Claude Code asks you to approve the project's MCP server (`operator/.mcp.json`).
Approve it. `operator/CLAUDE.md` is the robot manual Claude reads: services, coordinates, camera
orientation, the arm's limits and a pick recipe.

**On the Claude API instead of your subscription:** create a key at console.anthropic.com (API Keys; the
account needs credits), then start Claude Code with it in that terminal only:

```bash
read -rs ANTHROPIC_API_KEY && export ANTHROPIC_API_KEY    # paste the key, Enter (stays out of shell history)
cd operator && claude --model claude-opus-5-5           # say yes when it asks to use the API key
```

Usage is then billed per token on that API account (each 640x480 camera frame is ~400 input tokens). `unset ANTHROPIC_API_KEY` goes back to your normal login.

**Through the Claude Agent SDK instead of Claude Code** (`operator/run_sdk.py`): the same manual and MCP server,
run by the Agent SDK. Use it when your API credit covers the Agent SDK and the API but not Claude Code, as promotional
"API credit" can. It needs `ANTHROPIC_API_KEY` and refuses to start without it, so it never falls back to your
claude.ai login. Claude gets only the robot's MCP tools (no shell, no file edits) and loads no user settings.

```bash
cd operator
uv venv --python 3.12 .venv-sdk && VIRTUAL_ENV=$PWD/.venv-sdk uv pip install claude-agent-sdk   # once
read -rs ANTHROPIC_API_KEY && export ANTHROPIC_API_KEY
.venv-sdk/bin/python run_sdk.py                  # Opus 5.5, effort medium; --effort high, --max-usd 5
```

Type at `you>`. Ctrl-C while Claude works interrupts it; Ctrl-C at the prompt or `/quit` ends the session; `/cost`
prints the spend. The first line it prints says which key it bills (`billed via ANTHROPIC_API_KEY`).

Two windows open: the MuJoCo viewer (the arm, from any angle you drag to) and the camera window (what Claude
sees, plus its last command and the result). **SPACE in the camera window stops the arm at once**, without
waiting for Claude. `scripts/run.sh sim --no-viewer` skips the MuJoCo window.

## The real arm

The real backend is untested on hardware so far. Bring it up in steps:

1. `scripts/run.sh probe`: read-only, no ROS, no torque. Checks the follower port (by-id), the bus voltage
   (under 9 V = you're on the leader or the 12 V supply is off), and that every motor's EEPROM calibration
   matches `follower_white.json`. Then it prints live joint angles: move the arm by hand and check they make
   sense. 0 deg = the middle of each joint's range, the same numbers as the sim.
2. `scripts/run.sh real-readonly`: ROS, cameras and the camera window with the torque OFF. Every move is
   refused. Check both cameras show up, and point the gripper down: the wrist image should have "away from the
   robot" at the top and the robot's right on the right. If not, set `rotate` in `config/so101.yaml`.
3. `scripts/run.sh real`: torque on. Put the arm in its rest pose first. It starts by holding exactly where it
   is. **Ctrl-C makes the arm move**: it drives back to that start pose, then switches the torque off. If it
   can't get back, the torque stays on (the arm doesn't drop) and it tells you; hold the arm and run
   `scripts/run.sh torque-off`. Begin with slow, high moves.

What protects the arm: joint targets stay 3 deg inside the calibrated ranges and are rate-limited per tick.
A joint that lags 20 deg behind for 0.5 s stops the move (hold position). Routes avoid the table and
`keep_out_boxes`. Speed is capped at 100 deg/s × `speed`. rosbridge listens on 127.0.0.1 only, and ROS
traffic stays on this computer (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`). Self-collision with the base is
only approximated (a keep-out cylinder for the gripper tip and wrist).

Not on the real arm yet: `pixel_to_table` and the wrist-camera aim crosshair (both need the cameras
calibrated to the arm). Claude centres objects by eye with the wrist camera instead.

## The real arm on a Raspberry Pi (remote)

When the follower and both cameras hang off a Raspberry Pi running the teleop host from
so101-remote-teleop (`python -m rtele.host` on the Pi), this computer drives it over
Wi-Fi. The Pi keeps all its own protections (calibration checks, range clamps, speed cap, slow catch-up,
watchdog hold, Ctrl-C parks and switches the torque off); this side stands in for the leader arm.

1. On the Pi, in your own terminal: `cd so101-remote-teleop && .venv/bin/python -m rtele.host --mode readonly`
   (dry run: torque off), later without `--mode readonly`.
2. Here: `scripts/run.sh remote`, then `cd operator && claude --model claude-opus-5-5`.
3. To stop: Ctrl-C in the `run.sh` terminal first (the arm goes back to where it started), then Ctrl-C on the
   Pi (it parks and switches the torque off).

Settings are under `remote:` in `config/so101.yaml` (Pi host name, path to the so101-remote-teleop repo, which
Pi camera is `wrist`). Speed is capped at 0.3 there, moves account for the Wi-Fi delay, and a quiet link or a
second sender (the leader-arm teleop) stops the arm. Close the leader-arm teleop first.

## Layout

| path | what |
|---|---|
| `so101_mcp/arm_node.py` | the ROS 2 node: services, `/so101/state`, `/joint_states`, sim camera topics |
| `so101_mcp/motion.py` | requests → planned, timed moves; gripper; blocked detection |
| `so101_mcp/kinematics.py` | FK, IK (position + pitch), collision checks, RRT-Connect (from S.H.E.A.R `sim/rrt.py`) |
| `so101_mcp/model.py` | MuJoCo scene: SO-101 + finger pads + `tcp` site + cameras + table (+ cubes, bowl) |
| `so101_mcp/sim_backend.py` | physics thread, EGL camera renders, viewer window, birdseye grid, wrist crosshair |
| `so101_mcp/real_backend.py` | Feetech bus: start-up checks, lerobot follower settings, 50 Hz goal/position loop, `probe` |
| `so101_mcp/remote_backend.py` | the follower on a Raspberry Pi: speaks the so101-remote-teleop protocol, camera passthrough |
| `so101_mcp/calib.py` | lerobot calibration ↔ joint angles (B.L.U.S.H `arm_map.py`) |
| `so101_mcp/camera_node.py` | real USB cameras → the same JPEG topics as the sim |
| `so101_mcp/viewer.py` | the camera window (SPACE = stop) |
| `ws/src/so101_mcp_interfaces` | the service types (colcon) |
| `operator/` | where you start Claude: `.mcp.json` (ros-mcp-server) + `CLAUDE.md` (robot manual) |
| `config/so101.yaml` | ports, cameras, speeds, limits, keep-out boxes, named poses |
| `scripts/` | `setup.sh`, `run.sh`, `selftest_sim.py`, `test_ros.py` (node over rclpy), `test_mcp.py` (the full Claude path) |

## Tests

With `scripts/run.sh sim` running (or `--no-viewer`):

```bash
.venv/bin/python scripts/test_ros.py    # services + cameras over plain ROS 2
.venv/bin/python scripts/test_mcp.py    # the exact path Claude uses: MCP stdio -> rosbridge -> node
```

## Troubleshooting

- **rosbridge dies at start** with `undefined symbol: has_buffer_fields_...` in `logs/rosbridge.log`: the
  rosbridge package is from a newer ROS sync than the rest of your ROS install. ROS packages must all come
  from one sync. Update the installed ROS packages:
  `pkexec apt-get install --only-upgrade $(apt list --upgradable 2>/dev/null | grep -o '^ros-lyrical-[^/]*')`,
  then re-run `scripts/setup.sh` (rebuilds the service types).
- **Claude says it can't connect**: is `scripts/run.sh` still running? `logs/rosbridge.log` should show
  `Rosbridge WebSocket server started on port 9090`.
- **Python errors about rclpy**: always go through `scripts/run.sh` / `scripts/env.sh`. rclpy only works in
  the system Python, not conda.

## Git

Work happens on `dev`. `main` is protected and only takes PRs from `dev`; the
`only-dev-into-main` check enforces that.
