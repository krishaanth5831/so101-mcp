"""so101-mcp: drive an SO-101 arm (real or MuJoCo) from an LLM through ROS 2, rosbridge and ros-mcp-server."""
import os

# MuJoCo picks its GL backend when it is first imported. Camera renders go through EGL (offscreen, any thread);
# the sim's viewer window uses GLFW on its own regardless (B.L.U.S.H so101_mujoco does the same).
os.environ.setdefault("MUJOCO_GL", "egl")
