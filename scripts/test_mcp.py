"""End-to-end test through the exact path Claude uses: ros-mcp-server (stdio MCP) -> rosbridge -> the so101 node.

Needs the robot side running (scripts/run.sh sim; or real / remote, where pixel_to_table must be refused). Talks MCP JSON-RPC to `uvx ros-mcp` like Claude Code does,
calls the tools Claude would call, and saves the camera images it gets back into logs/test_mcp/.

    .venv/bin/python scripts/test_mcp.py            (robot side must already be up)
"""
import base64
import json
import pathlib
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "logs" / "test_mcp"
CMD = json.loads((ROOT / "operator" / ".mcp.json").read_text())["mcpServers"]["ros-mcp-server"]


class MCP:
    def __init__(self):
        OUT.mkdir(parents=True, exist_ok=True)
        self.p = subprocess.Popen([CMD["command"], *CMD["args"]], cwd=OUT, stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=open(OUT / "mcp_stderr.log", "w"), text=True)
        self.n = 0
        self.rpc("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                "clientInfo": {"name": "so101-test", "version": "0"}})
        self.send({"jsonrpc": "2.0", "method": "notifications/initialized"})

    def send(self, msg):
        self.p.stdin.write(json.dumps(msg) + "\n")
        self.p.stdin.flush()

    def rpc(self, method, params):
        self.n += 1
        self.send({"jsonrpc": "2.0", "id": self.n, "method": method, "params": params})
        while True:
            line = self.p.stdout.readline()
            if not line:
                raise RuntimeError("MCP server exited; see logs/test_mcp/mcp_stderr.log")
            msg = json.loads(line)
            if msg.get("id") == self.n:
                if "error" in msg:
                    raise RuntimeError(msg["error"])
                return msg["result"]

    def tool(self, name, **args):
        t = time.time()
        res = self.rpc("tools/call", {"name": name, "arguments": args})
        texts, images = [], []
        for c in res.get("content", []):
            if c["type"] == "text":
                texts.append(c["text"])
            elif c["type"] == "image":
                images.append(base64.b64decode(c["data"]))
        return texts, images, time.time() - t

    def close(self):
        self.p.terminate()


def main():
    m = MCP()
    tools = m.rpc("tools/list", {})["tools"]
    print(f"{len(tools)} MCP tools:", ", ".join(t["name"] for t in tools))
    fails = 0

    def check(label, cond, detail=""):
        nonlocal fails
        fails += not cond
        print(f"{'PASS' if cond else 'FAIL'}  {label}  {detail}")

    txt, _, _ = m.tool("get_services")
    check("so101 services visible", "/so101/move_to" in txt[0], txt[0][:300])
    txt, _, _ = m.tool("get_service_details", service="/so101/move_to")
    check("MoveTo type details", "pitch_deg" in txt[0], txt[0][:300])

    def call(service, srv_type, args, timeout=30):
        """ros-mcp's call_service answers {"success": <rosbridge ok>, "result": <the srv response fields>}.
        Returns (srv response dict, its message parsed as JSON when it is JSON, seconds)."""
        txt, _, dt = m.tool("call_service", service_name=service, service_type=srv_type, request=args,
                            timeout=timeout)
        out = json.loads(txt[0]) if txt and txt[0].startswith("{") else {"raw": txt}
        res = out.get("result", {}) if isinstance(out.get("result"), dict) else {}
        try:
            msg = json.loads(res.get("message", ""))
        except (TypeError, json.JSONDecodeError):
            msg = {}
        if not res:
            print("   raw:", json.dumps(out)[:300])
        return res, msg, dt

    res, st, _ = call("/so101/get_state", "std_srvs/srv/Trigger", {})
    check("get_state", "tool" in st, json.dumps(st)[:300])
    sim = st.get("mode") == "sim"

    for cam in (("birdseye_grid", "wrist") if sim else ("birdseye", "wrist")):
        txt, imgs, dt = m.tool("subscribe_once", topic=f"/cameras/{cam}/image/compressed",
                               msg_type="sensor_msgs/msg/CompressedImage", expects_image="true", timeout=5)
        if imgs:
            (OUT / f"{cam}_before.jpg").write_bytes(imgs[0])
        check(f"image from {cam}", bool(imgs), f"{len(imgs[0]) if imgs else 0} bytes, {dt:.1f}s")

    res, msg, dt = call("/so101/named_pose", "so101_mcp_interfaces/srv/NamedPose", {"name": "ready"})
    check("named_pose ready", res.get("success") is True, f"{json.dumps(msg)[:250]} ({dt:.1f}s)")
    # only x, y, z given: pitch (-90), roll (0) and speed (0.5) must come from the .srv defaults through rosbridge
    res, msg, dt = call("/so101/move_to", "so101_mcp_interfaces/srv/MoveTo", {"x_cm": 22, "y_cm": 5, "z_cm": 6})
    check("move_to with default pitch", res.get("success") is True and msg.get("tool", {}).get("pitch_deg", 0) < -85,
          f"{json.dumps(msg)[:250]} ({dt:.1f}s)")
    res, msg, dt = call("/so101/move_to", "so101_mcp_interfaces/srv/MoveTo", {"x_cm": 20, "y_cm": 0, "z_cm": 15})
    check("unreachable target refused with a suggestion", res.get("success") is False
          and ("works_with_pitch_deg" in msg or "works_at_z_cm" in msg), json.dumps(msg)[:250])
    res, msg, dt = call("/so101/gripper", "so101_mcp_interfaces/srv/Gripper", {"open_percent": 35})
    check("gripper", res.get("success") is True, json.dumps(msg)[:200])
    res, msg, dt = call("/so101/pixel_to_table", "so101_mcp_interfaces/srv/PixelToTable", {"u": 320, "v": 240})
    if sim:
        check("pixel_to_table", res.get("success") is True, json.dumps(res)[:200])
    else:                               # the real cameras aren't calibrated to the table: must say so, not guess
        check("pixel_to_table refused on the real arm", res.get("success") is False, json.dumps(res)[:200])
    txt, imgs, _ = m.tool("subscribe_once", topic="/cameras/wrist/image/compressed",
                          msg_type="sensor_msgs/msg/CompressedImage", expects_image="true", timeout=5)
    if imgs:
        (OUT / "wrist_after.jpg").write_bytes(imgs[0])
    m.close()
    print(f"\n{'ALL PASSED' if not fails else f'{fails} FAILED'}; images in {OUT}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
