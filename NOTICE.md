# Third-party files

## SO-101 model

`assets/so101/` (fetched by `scripts/fetch_so101.sh`, not committed) comes from TheRobotStudio/SO-ARM100
(https://github.com/TheRobotStudio/SO-ARM100), commit a758567c3978dfeefe282ede0500085a48fe8f78,
`Simulation/SO101/`, under the Apache License 2.0 (https://www.apache.org/licenses/LICENSE-2.0).
`so101_mcp/model.py` modifies it at load time: the stock jaw meshes become visual only, boxes stand in for
the fingers as colliders, a `tcp` site and a wrist camera are added, and the joint ranges and gripper
travel are set to the real follower's.

## Code from B.L.U.S.H and S.H.E.A.R

- `scripts/fetch_so101.sh`: copied from S.H.E.A.R / B.L.U.S.H `sim/fetch_so101.sh`.
- `so101_mcp/calib.py`: the ticks <-> angle mapping of B.L.U.S.H `sim/arm_map.py`.
- `so101_mcp/model.py`: finger-pad slabs (`_mesh_verts`, `_slabs`, constants) from S.H.E.A.R `sim/scene.py`;
  the wrist camera position from B.L.U.S.H `sim/scene.py`.
- `so101_mcp/kinematics.py`: RRT-Connect + shortcutting from S.H.E.A.R `sim/rrt.py`.

## lerobot

`so101_mcp/real_backend.py` mirrors lerobot's (Apache-2.0) STS3215 control table, its follower `configure()`
settings and its scservo packet-timeout fix, so the arm behaves as it does under lerobot.
