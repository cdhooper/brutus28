# galre MCP server and `galctl`

galre runs are long: it drives a Brutus-28 over one serial port for minutes to
hours and leaves the result on disk. These helpers start, watch and stop such
runs on the board's host **over ssh**, so you are not hand-rolling
`nohup`/`tail`/`kill` each time. The host stays a plain ssh target — nothing to
install on it.

Two front ends over the same `galre_ops`:

- **`galctl`** — a command line, for a terminal.
- **`server.py`** — a Model Context Protocol server (stdio), for an agent.
  Dependency-free: plain `python3`, no packages to install here or on the host.

## Configuration (environment)

| Variable | Meaning | Default |
|---|---|---|
| `GALRE_SSH` | ssh destination and options | `asgard` |
| `GALRE_SRC` | galtools directory on the host | `…/galre-reglatch/src-bf4/galtools` |
| `GALRE_RUNS` | runs directory on the host | `…/galre-reglatch/runs` |
| `GALRE_PORT` | Brutus-28 serial device on the host | the eebugs by-id path |
| `GALRE_PY` | python on the host | `python3` |

Through a jump host: `GALRE_SSH="-J my.scsi.me asgard"`.

## `galctl`

```
galctl list                       # every run, running first, with capture size
galctl status NAME                # state, pid, capture growth, log tail
galctl tail NAME [-n 60]
galctl result NAME                # the recovered .pld (once finished)
galctl run NAME -d GAL20V8 -s plcc28 [--fix 6-9=0] [-- --no-serial --survey 128]
galctl stop NAME
```

Example: `GALRE_SSH="-J my.scsi.me asgard" python3 galctl.py status FM`

## MCP server

Tools: `galre_list`, `galre_status`, `galre_tail`, `galre_result`, `galre_run`,
`galre_stop`. Register it with your MCP client (paths and env are yours, not
committed upstream):

```json
{
  "mcpServers": {
    "galre": {
      "command": "python3",
      "args": ["/ABS/PATH/brutus28/galtools/mcp/server.py"],
      "env": {
        "GALRE_SSH": "-J my.scsi.me asgard",
        "GALRE_SRC": "/home/you/tmp/galre-reglatch/src-bf4/galtools",
        "GALRE_RUNS": "/home/you/tmp/galre-reglatch/runs",
        "GALRE_PORT": "/dev/serial/by-id/usb-eebugs_..._-if00"
      }
    }
  }
}
```

## How a run is tracked

A run named `NAME` keeps, under the runs directory: `NAME/` (galre's `-o`
output: `capture.jsonl`, `report.txt`, and `NAME.pld`/`NAME.jed` once it
reverses), `NAME.log`, `NAME.status` (`start …` then `exit CODE …`), and
`NAME.pid` (galre's own pid, removed when it exits).

- **`run`** refuses if the serial port is busy (a run is in progress) or the
  name already exists, so a live capture is never clobbered. Progress is the
  growth of `capture.jsonl` (galre prints only milestones), reported by
  `status` as capture bytes and how long since it last grew.
- **`stop`** kills galre's process, then sends `0x03` on the serial port so the
  firmware aborts and powers the PLD off, and marks the run `stopped`.

## Tests

`python3 test_galre_mcp.py` — input validation and the full MCP protocol
(initialize / tools/list / tools/call, error paths) with `galre_ops` stubbed.
No ssh, no board, no network.
