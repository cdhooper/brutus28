#!/usr/bin/env python3
"""Board-free tests for the galre MCP server and ops.

Covers input validation and the MCP JSON-RPC protocol (initialize, tools/list,
tools/call dispatch and error paths) with galre_ops stubbed, so it runs with no
ssh, no board and no network.  Run: python3 test_galre_mcp.py
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import galre_ops as ops
import server

PASS = 0
FAIL = 0


def check(cond, msg):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        print("FAIL:", msg)


# -- validation (pure, no ssh) ---------------------------------------------

def test_validation():
    for bad in ["", ".hidden", "-x", "a b", "a/b", "x" * 65, "a;b"]:
        try:
            ops._check_name(bad)
            check(False, f"accepted bad name {bad!r}")
        except ValueError:
            check(True, "")
    for good in ["FM", "P20V8", "u304", "a.b-c_d"]:
        ops._check_name(good)
        check(True, "")

    # run() validates device/socket/fix/extra before touching ssh
    for kw in [dict(device="BOGUS", socket="plcc28"),
               dict(device="GAL20V8", socket="bad"),
               dict(device="GAL20V8", socket="plcc28", fix="hack; rm"),
               dict(device="GAL20V8", socket="plcc28", extra=["--ok", "$(evil)"])]:
        try:
            ops.run("x", **kw)
            check(False, f"run accepted bad args {kw}")
        except ValueError:
            check(True, "")
        except ops.GalreError:
            check(False, f"run reached ssh with bad args {kw}")


# -- MCP protocol (ops stubbed) --------------------------------------------

def _drive(messages):
    """Feed JSON-RPC messages through the server, collect replies."""
    out = []
    server._send = lambda m: out.append(m)
    for m in messages:
        server.handle(m)
    return out


def test_protocol():
    # stub ops so no ssh happens
    ops_backup = {}
    for n, fn in {
        "list_runs": lambda: [{"name": "FM", "running": False,
                               "capture_bytes": 11, "status": "exit 0"}],
        "status": lambda name, log_lines=14: {"name": name, "state": "running",
                                              "exit_code": None, "status_line": "start",
                                              "pid": "1", "capture_bytes": 1,
                                              "capture_idle_s": 2, "have_pld": False,
                                              "log_tail": "x"},
        "result": lambda name: {"name": name, "pld": "Name FM;", "report_tail": "identical",
                                "jed_present": True},
        "run": lambda *a, **k: {"name": a[0], "pid": "999", "device": a[1], "socket": a[2],
                                "fix": k.get("fix"), "extra": k.get("extra") or []},
        "stop": lambda name: {"name": name, "stopped": True, "detail": "KILLED=1",
                              "note": "killed"},
        "tail": lambda name, lines=40: "line1\nline2",
    }.items():
        ops_backup[n] = getattr(ops, n)
        setattr(ops, n, fn)
    try:
        r = _drive([{"jsonrpc": "2.0", "id": 1, "method": "initialize",
                     "params": {"protocolVersion": "2024-11-05"}}])
        check(r[0]["result"]["serverInfo"]["name"] == "galre", "initialize serverInfo")
        check("tools" in r[0]["result"]["capabilities"], "initialize advertises tools")

        r = _drive([{"jsonrpc": "2.0", "id": 2, "method": "tools/list"}])
        names = {t["name"] for t in r[0]["result"]["tools"]}
        check(names == {"galre_list", "galre_status", "galre_tail",
                        "galre_result", "galre_run", "galre_stop"}, "tools/list names")

        r = _drive([{"jsonrpc": "2.0", "id": 3, "method": "tools/call",
                     "params": {"name": "galre_status", "arguments": {"name": "FM"}}}])
        body = json.loads(r[0]["result"]["content"][0]["text"])
        check(body["state"] == "running" and not r[0]["result"]["isError"], "status call")

        r = _drive([{"jsonrpc": "2.0", "id": 4, "method": "tools/call",
                     "params": {"name": "galre_result", "arguments": {"name": "FM"}}}])
        check("Name FM;" in r[0]["result"]["content"][0]["text"], "result returns pld text")

        r = _drive([{"jsonrpc": "2.0", "id": 5, "method": "tools/call",
                     "params": {"name": "galre_run",
                                "arguments": {"name": "Z", "device": "GAL20V8",
                                              "socket": "plcc28"}}}])
        check(json.loads(r[0]["result"]["content"][0]["text"])["pid"] == "999", "run call")

        # unknown tool -> isError, not a crash
        r = _drive([{"jsonrpc": "2.0", "id": 6, "method": "tools/call",
                     "params": {"name": "nope", "arguments": {}}}])
        check("error" in r[0] or r[0]["result"].get("isError"), "unknown tool errors cleanly")

        # a tool raising GalreError -> isError text, server stays up
        ops.status = lambda name, log_lines=14: (_ for _ in ()).throw(ops.GalreError("boom"))
        r = _drive([{"jsonrpc": "2.0", "id": 7, "method": "tools/call",
                     "params": {"name": "galre_status", "arguments": {"name": "Q"}}}])
        check(r[0]["result"]["isError"] and "boom" in r[0]["result"]["content"][0]["text"],
              "tool error surfaced as isError")

        # notification (no id) -> no reply
        r = _drive([{"jsonrpc": "2.0", "method": "notifications/initialized"}])
        check(r == [], "notification produces no reply")

        # unknown request method -> JSON-RPC error
        r = _drive([{"jsonrpc": "2.0", "id": 8, "method": "frobnicate"}])
        check(r[0].get("error", {}).get("code") == -32601, "unknown method -> -32601")
    finally:
        for n, fn in ops_backup.items():
            setattr(ops, n, fn)


if __name__ == "__main__":
    test_validation()
    test_protocol()
    print(f"\n{PASS} passed, {FAIL} failed")
    raise SystemExit(1 if FAIL else 0)
