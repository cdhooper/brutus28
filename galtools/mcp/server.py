#!/usr/bin/env python3
"""galre MCP server - start, watch and stop Brutus-28 galre runs as tools.

A dependency-free Model Context Protocol server over stdio (newline-delimited
JSON-RPC 2.0), so it runs with a plain python3 and nothing to install, here or
on the board's host.  It exposes galre_ops: an agent can start a run, poll its
state (including capture growth, the live progress signal), read the recovered
.pld, and stop a run cleanly.

Register it with your MCP client, e.g. in a project .mcp.json:

  {
    "mcpServers": {
      "galre": {
        "command": "python3",
        "args": ["/ABS/PATH/brutus28/galtools/mcp/server.py"],
        "env": {
          "GALRE_SSH": "-J my.scsi.me asgard",
          "GALRE_SRC": "/home/you/tmp/galre-reglatch/src-bf4/galtools",
          "GALRE_RUNS": "/home/you/tmp/galre-reglatch/runs",
          "GALRE_PORT": "/dev/serial/by-id/usb-eebugs_Brutus28_..._-if00"
        }
      }
    }
  }
"""
import json
import os
import sys
import traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import galre_ops as ops  # noqa: E402

PROTO = "2024-11-05"
SERVER_INFO = {"name": "galre", "version": "0.1.0"}

TOOLS = [
    {
        "name": "galre_list",
        "description": "List galre runs on the board host, newest/running first, "
                       "with state and capture size.",
        "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
    },
    {
        "name": "galre_status",
        "description": "State of one galre run: running/done/failed/stopped, exit code, "
                       "pid, capture bytes and how long since it last grew (the live "
                       "progress signal), whether a .pld exists, and the log tail.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "log_lines": {"type": "integer", "default": 14}},
            "required": ["name"], "additionalProperties": False},
    },
    {
        "name": "galre_tail",
        "description": "Last N lines of a run's log.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "lines": {"type": "integer", "default": 40}},
            "required": ["name"], "additionalProperties": False},
    },
    {
        "name": "galre_result",
        "description": "The recovered CUPL .pld of a finished run, plus whether a .jed "
                       "exists and the report's last lines. Errors if not finished.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"}},
            "required": ["name"], "additionalProperties": False},
    },
    {
        "name": "galre_run",
        "description": "Start a galre board run under nohup and return its pid. Refuses "
                       "if the serial port is busy (a run in progress) or the name "
                       "exists, so a live capture is never clobbered. Use --fix via "
                       "'fix' to hold known-strapped input pins and cut runtime.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "device": {"type": "string", "enum": list(ops.DEVICES)},
            "socket": {"type": "string", "enum": list(ops.SOCKETS)},
            "fix": {"type": "string", "description": "e.g. 6-9=0,13=1"},
            "extra": {"type": "array", "items": {"type": "string"},
                      "description": "extra galre args, e.g. [\"--no-serial\",\"--survey\",\"128\"]"},
            "allow_busy": {"type": "boolean", "default": False}},
            "required": ["name", "device", "socket"], "additionalProperties": False},
    },
    {
        "name": "galre_stop",
        "description": "Stop a running galre: kill its process, send 0x03 on the serial "
                       "port so the firmware aborts and powers the PLD off, mark stopped.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"}},
            "required": ["name"], "additionalProperties": False},
    },
]

_TOOL_NAMES = {t["name"] for t in TOOLS}


def _dispatch_tool(name, args):
    if name == "galre_list":
        return ops.list_runs()
    if name == "galre_status":
        return ops.status(args["name"], log_lines=args.get("log_lines", 14))
    if name == "galre_tail":
        return ops.tail(args["name"], lines=args.get("lines", 40))
    if name == "galre_result":
        return ops.result(args["name"])
    if name == "galre_run":
        return ops.run(args["name"], args["device"], args["socket"],
                       fix=args.get("fix"), extra=args.get("extra"),
                       allow_busy=args.get("allow_busy", False))
    if name == "galre_stop":
        return ops.stop(args["name"])
    raise ops.GalreError(f"unknown tool {name!r}")


def _result_text(name, value):
    if name == "galre_result":
        txt = value["pld"]
        txt += f"\n\n# jed: {'present' if value['jed_present'] else 'missing'}"
        if value.get("report_tail"):
            txt += "\n# report tail:\n# " + value["report_tail"].replace("\n", "\n# ")
        return txt
    if name == "galre_tail":
        return value
    return json.dumps(value, indent=2)


def _send(msg):
    sys.stdout.write(json.dumps(msg) + "\n")
    sys.stdout.flush()


def _reply(mid, result=None, error=None):
    if error is not None:
        _send({"jsonrpc": "2.0", "id": mid, "error": error})
    else:
        _send({"jsonrpc": "2.0", "id": mid, "result": result})


def handle(msg):
    method = msg.get("method")
    mid = msg.get("id")
    is_request = mid is not None
    if method == "initialize":
        client_proto = (msg.get("params") or {}).get("protocolVersion")
        _reply(mid, {"protocolVersion": client_proto or PROTO,
                     "capabilities": {"tools": {}},
                     "serverInfo": SERVER_INFO})
    elif method == "notifications/initialized":
        pass  # notification, no reply
    elif method == "ping":
        _reply(mid, {})
    elif method == "tools/list":
        _reply(mid, {"tools": TOOLS})
    elif method == "tools/call":
        params = msg.get("params") or {}
        name = params.get("name")
        args = params.get("arguments") or {}
        if name not in _TOOL_NAMES:
            _reply(mid, error={"code": -32602, "message": f"unknown tool {name!r}"})
            return
        try:
            value = _dispatch_tool(name, args)
            _reply(mid, {"content": [{"type": "text", "text": _result_text(name, value)}],
                         "isError": False})
        except (ops.GalreError, ValueError) as e:
            _reply(mid, {"content": [{"type": "text", "text": f"error: {e}"}],
                         "isError": True})
        except Exception as e:  # keep the server alive on an unexpected failure
            _reply(mid, {"content": [{"type": "text",
                                      "text": "error: " + "".join(
                                          traceback.format_exception_only(type(e), e)).strip()}],
                         "isError": True})
    elif is_request:
        _reply(mid, error={"code": -32601, "message": f"method not found: {method}"})
    # else: unknown notification, ignore


def main():
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            continue
        try:
            handle(msg)
        except Exception:
            # never let one message kill the loop
            if msg.get("id") is not None:
                _reply(msg["id"], error={"code": -32603, "message": "internal error"})


if __name__ == "__main__":
    main()
