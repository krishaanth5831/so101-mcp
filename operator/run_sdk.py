"""run_sdk.py: the SO-101 operator on the Claude Agent SDK, billed to an API key (K7, 2026-12-10).

The same operator as `claude` in this folder: the same robot manual (CLAUDE.md as the system prompt) and the
same ros-mcp server (.mcp.json), but run through the Agent SDK. Why: K7's promotional API credit covers the
Agent SDK and the API, not Claude Code (Console billing page, 2026-12-10).

    read -rs ANTHROPIC_API_KEY && export ANTHROPIC_API_KEY      # paste the key, Enter
    .venv-sdk/bin/python run_sdk.py                              # Opus 5.5, effort medium
    .venv-sdk/bin/python run_sdk.py --effort high --max-usd 5    # deeper thinking, stop the session at $5

Type instructions at `you>`. Ctrl-C while the arm works interrupts Claude (the arm finishes its current move;
the robot side's SPACE / Ctrl-C stops the arm itself). Ctrl-C or /quit at the prompt ends the session.
/cost prints what the session has spent so far.

What Claude can do here: only the ros-mcp tools (call ROS services, read camera images, read topics). Every
built-in tool (shell, file edits, web) is switched off, and no user or project settings are loaded.
⚠️ Without ANTHROPIC_API_KEY this refuses to start: the SDK would otherwise fall back to the claude.ai login.
"""
import argparse
import asyncio
import json
import os
import pathlib
import sys

from claude_agent_sdk import (
    AssistantMessage,
    ClaudeAgentOptions,
    ClaudeSDKClient,
    ResultMessage,
    SystemMessage,
    TextBlock,
    ToolResultBlock,
    ToolUseBlock,
    UserMessage,
)

HERE = pathlib.Path(__file__).resolve().parent
SERVER = "ros-mcp-server"                   # the key in .mcp.json; its tools are mcp__ros-mcp-server__<tool>


def options(a):
    servers = json.loads((HERE / ".mcp.json").read_text())["mcpServers"]
    return ClaudeAgentOptions(
        model=a.model,
        effort=a.effort,
        system_prompt=(HERE / "CLAUDE.md").read_text(),
        mcp_servers=servers,
        strict_mcp_config=True,              # only the servers above, never another .mcp.json
        tools=[],                            # no built-in tools at all
        allowed_tools=[f"mcp__{SERVER}"],    # every tool of the robot's MCP server runs without a prompt
        permission_mode="dontAsk",           # anything else is denied, never asked
        setting_sources=[],                  # no user / project / local settings (hooks, plugins, logins)
        cwd=str(HERE),                       # ros-mcp saves received camera images under ./camera
        max_budget_usd=a.max_usd,
    )


def show(msg, state):
    """Print one SDK message; returns True at the end of a turn."""
    if isinstance(msg, SystemMessage) and msg.subtype == "init":
        src = msg.data.get("apiKeySource")
        mcp = {s.get("name"): s.get("status") for s in msg.data.get("mcp_servers", [])}
        print(f"[session: model {msg.data.get('model')}, billed via {src}, MCP {mcp}]")
        if src != "ANTHROPIC_API_KEY":
            print("⚠️  not billed to ANTHROPIC_API_KEY: stopping so it doesn't use the subscription")
            state["abort"] = True
    elif isinstance(msg, AssistantMessage):
        for b in msg.content:
            if isinstance(b, TextBlock) and b.text.strip():
                print(f"\nclaude> {b.text.strip()}")
            elif isinstance(b, ToolUseBlock):
                args = json.dumps(b.input)
                print(f"  -> {b.name.removeprefix(f'mcp__{SERVER}__')} {args[:160]}{'...' if len(args) > 160 else ''}")
    elif isinstance(msg, UserMessage) and isinstance(msg.content, list):
        for b in msg.content:
            if isinstance(b, ToolResultBlock) and b.is_error:
                print(f"  !! tool error: {str(b.content)[:200]}")
    elif isinstance(msg, ResultMessage):
        state["usd"] = msg.total_cost_usd or state["usd"]
        if msg.is_error:
            print(f"[turn ended with an error: {msg.subtype} {msg.errors or msg.result or ''}]")
        print(f"[session so far: ${state['usd']:.2f}]")
        return True
    return False


async def turn(client, state):
    async for msg in client.receive_response():
        show(msg, state)


async def ainput(prompt):
    """input() on the event loop, so Ctrl-C (which cancels the main task) never leaves a thread hanging."""
    print(prompt, end="", flush=True)
    loop = asyncio.get_running_loop()
    fut = loop.create_future()
    loop.add_reader(sys.stdin, lambda: fut.done() or fut.set_result(sys.stdin.readline()))
    try:
        line = await fut
    finally:
        loop.remove_reader(sys.stdin)
    if not line:
        raise EOFError
    return line


async def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--model", default="claude-opus-5-5")
    ap.add_argument("--effort", default="medium", choices=["low", "medium", "high", "xhigh", "max"])
    ap.add_argument("--max-usd", type=float, default=None, help="end the session once it has cost this much")
    a = ap.parse_args()
    if not os.environ.get("ANTHROPIC_API_KEY"):
        sys.exit("ANTHROPIC_API_KEY isn't set in this terminal:\n"
                 "  read -rs ANTHROPIC_API_KEY && export ANTHROPIC_API_KEY   (paste the key, Enter)")

    state = {"usd": 0.0, "abort": False}
    async with ClaudeSDKClient(options=options(a)) as client:
        first = "Call /so101/get_state and tell me in one line what mode the robot is in and what you see."
        print(f"you> {first}")
        await client.query(first)
        await turn(client, state)
        while not state["abort"]:
            try:
                text = (await ainput("\nyou> ")).strip()
            except (EOFError, asyncio.CancelledError):   # Ctrl-D, or Ctrl-C at the prompt: quit
                break
            if text in ("/quit", "/exit"):
                break
            if text == "/cost":
                print(f"[session so far: ${state['usd']:.2f}]")
                continue
            if not text:
                continue
            await client.query(text)
            task = asyncio.create_task(turn(client, state))
            try:
                await asyncio.shield(task)
            except asyncio.CancelledError:   # Ctrl-C during a turn: asyncio cancels the main task
                asyncio.current_task().uncancel()
                print("\n[interrupting Claude...]")
                await client.interrupt()
                await task          # drain the interrupted turn before the next instruction
    print(f"[session ended: ${state['usd']:.2f}]")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[stopped]")
