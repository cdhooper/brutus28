#!/usr/bin/env python3
"""galctl - start, watch and stop galre board runs on a Brutus-28 host.

A thin command line over galre_ops, for driving long galre runs without
hand-rolling ssh/nohup/tail each time.  The same operations are exposed to an
agent by server.py (the galre MCP server).

  galctl list
  galctl status NAME
  galctl tail NAME [-n 60]
  galctl result NAME
  galctl run NAME -d GAL20V8 -s plcc28 [--fix 6-9=0] [-- --no-serial --survey 128]
  galctl stop NAME

Connection is configured by environment (see galre_ops): GALRE_SSH, GALRE_SRC,
GALRE_RUNS, GALRE_PORT.  Example for a remote host through a jump box:
  GALRE_SSH="-J my.scsi.me asgard" galctl status FM
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import galre_ops as ops  # noqa: E402


def _human_status(s):
    out = [f"{s['name']}: {s['state']}"]
    if s["exit_code"] is not None:
        out[0] += f" (exit {s['exit_code']})"
    out.append(f"  status : {s['status_line'] or '(none)'}")
    out.append(f"  pid    : {s['pid'] or '-'}")
    cap = s["capture_bytes"]
    idle = s["capture_idle_s"]
    out.append(f"  capture: {cap/1e6:.1f} MB"
               + (f", last grew {idle}s ago" if idle is not None else ""))
    out.append(f"  pld    : {'yes' if s['have_pld'] else 'not yet'}")
    if s["log_tail"]:
        out.append("  log tail:")
        out += [f"    {ln}" for ln in s["log_tail"].splitlines()[-14:]]
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="galctl", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    sp = sub.add_parser("status"); sp.add_argument("name"); sp.add_argument("-n", type=int, default=14)
    sp = sub.add_parser("tail"); sp.add_argument("name"); sp.add_argument("-n", type=int, default=40)
    sp = sub.add_parser("result"); sp.add_argument("name")
    sp = sub.add_parser("stop"); sp.add_argument("name")
    sp = sub.add_parser("run")
    sp.add_argument("name")
    sp.add_argument("-d", "--device", required=True, choices=ops.DEVICES)
    sp.add_argument("-s", "--socket", required=True, choices=ops.SOCKETS)
    sp.add_argument("--fix")
    sp.add_argument("--allow-busy", action="store_true")
    sp.add_argument("extra", nargs="*", help="extra galre args after --")
    args = ap.parse_args(argv)

    try:
        if args.cmd == "list":
            runs = ops.list_runs()
            if not runs:
                print("no runs")
                return 0
            for r in runs:
                flag = "RUNNING" if r["running"] else "       "
                print(f"{flag}  {r['name']:<16} {r['capture_bytes']/1e6:6.1f}MB  {r['status']}")
        elif args.cmd == "status":
            print(_human_status(ops.status(args.name, log_lines=args.n)))
        elif args.cmd == "tail":
            print(ops.tail(args.name, lines=args.n))
        elif args.cmd == "result":
            r = ops.result(args.name)
            print(r["pld"])
            print(f"\n# jed: {'present' if r['jed_present'] else 'missing'}")
            if r["report_tail"]:
                print("# report tail:\n# " + r["report_tail"].replace("\n", "\n# "))
        elif args.cmd == "run":
            r = ops.run(args.name, args.device, args.socket, fix=args.fix,
                        extra=args.extra, allow_busy=args.allow_busy)
            print(f"started {r['name']} (pid {r['pid']}): {r['device']} {r['socket']}"
                  + (f" --fix {r['fix']}" if r['fix'] else "")
                  + (" " + " ".join(r['extra']) if r['extra'] else ""))
        elif args.cmd == "stop":
            r = ops.stop(args.name)
            print(f"{r['name']}: {r['note']}")
    except (ops.GalreError, ValueError) as e:
        print(f"galctl: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
