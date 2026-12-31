#!/usr/bin/env python3
"""Zero-dependency stdio MCP server exposing T3 Build (Design it · Try it · Build it) to T3 Code."""

import json
import subprocess
import sys
from pathlib import Path

import commands
from open3dbuilds import __version__ as _VERSION

CLI = Path(__file__).resolve().parent / "cli.py"
SERVER_INFO = {"name": "t3-build", "version": _VERSION}
PROTOCOL_VERSION = "2024-11-05"

TOOLS = [command.mcp() for command in commands.BY_TOOL.values()]


def _run_cli(argv):
    proc = subprocess.run(
        [sys.executable, str(CLI), *argv],
        stdin=subprocess.DEVNULL,  # stdin of this process carries the MCP messages
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    out = proc.stdout.strip()
    err = proc.stderr.strip()
    if proc.returncode != 0 and not out:
        return _refuse(err or f"Exit code {proc.returncode}")
    text = out if out else err or "{}"
    return {"isError": proc.returncode != 0, "content": [{"type": "text", "text": text}]}


def _refuse(text):
    return {"isError": True, "content": [{"type": "text", "text": text}]}


def _dispatch(name, args):
    if isinstance(name, str) and name.startswith("open3dbuilds_"):
        name = "t3build_" + name[len("open3dbuilds_"):]
    if args is not None and not isinstance(args, dict):
        return _refuse("Invalid arguments: expected a JSON object")
    command = commands.BY_TOOL.get(name) if isinstance(name, str) else None
    if not command:
        return _refuse(f"Unknown tool: {name}")
    try:
        argv = command.argv(args or {})
    except ValueError as exc:
        return _refuse(str(exc))
    return _run_cli(argv)


def _answer(method, params):
    """The result of a request, or None for a method that this server does not have."""
    if method == "initialize":
        return {"protocolVersion": PROTOCOL_VERSION, "capabilities": {"tools": {}}, "serverInfo": SERVER_INFO}
    if method == "ping":
        return {}
    if method == "tools/list":
        return {"tools": TOOLS}
    if method != "tools/call":
        return None
    if not isinstance(params, dict):
        return _refuse("Invalid params: expected a JSON object")
    try:
        return _dispatch(params.get("name"), params.get("arguments"))
    except Exception as exc:
        return _refuse(f"Tool dispatch error: {exc}")


def main():
    for raw in sys.stdin:
        try:
            req = json.loads(raw)
        except ValueError:
            continue
        method, answer = req.get("method"), {"jsonrpc": "2.0", "id": req.get("id")}
        result = _answer(method, req.get("params") or {})
        if result is not None:
            answer["result"] = result
        elif method == "notifications/initialized" or answer["id"] is None:
            continue
        else:
            answer["error"] = {"code": -32601, "message": f"Method not found: {method}"}
        sys.stdout.write(json.dumps(answer, ensure_ascii=False) + "\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
