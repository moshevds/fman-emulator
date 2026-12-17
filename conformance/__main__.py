"""Run the conformance probes on the emulator.

    python3 -m conformance --profile mono-gateway-dk [probe ...] [--record FILE]
    python3 -m conformance --list

Runs against a fresh `fman_emu.soc.Ls1046a(profile)` wrapped in `EmuBoard`, kept across the
probes of one run.  --record writes `{probe: record}` as JSON for
`python3 -m conformance.compare`.  Real-hardware board runner support (`--board`) is kept on
a separate branch out of scope of the standalone emulator release.
"""
import argparse
import importlib.util
import json
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from conformance.probes import PROBES, RESEARCH  # noqa: E402
from fman_emu.profiles import list_profiles  # noqa: E402


def load_library(directory):
    """Import runner.py and fman.py from `directory` as a fresh pair (fman imports nothing of runner)."""
    lib = types.SimpleNamespace()
    for name in ("runner", "fman"):
        spec = importlib.util.spec_from_file_location(f"conformance_{name}", os.path.join(directory, f"{name}.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        setattr(lib, name, module)
    return lib


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("probes", nargs="*", help="probes to run (default: all, in order)")
    ap.add_argument("--profile", choices=list_profiles(), help="board profile to emulate (required unless --list)")
    ap.add_argument("--record", help="write the records as JSON")
    ap.add_argument("--list", action="store_true", help="list the probes")
    args = ap.parse_args(argv)
    if args.list:
        for name, fn in {**PROBES, **RESEARCH}.items():
            mark = " (research, by name)" if name in RESEARCH else ""
            print(f"{name:14} {(fn.__doc__ or '').strip().splitlines()[0]}{mark}")
        return 0
    if not args.profile:
        ap.error(f"--profile is required (available: {', '.join(list_profiles())})")
    names = args.probes or list(PROBES)
    for name in names:
        if name not in PROBES and name not in RESEARCH:
            ap.error(f"unknown probe {name!r}")
    from fman_emu.probe_runner import EmuBoard
    lib = load_library(os.path.join(HERE, "runner2"))
    board = EmuBoard(args.profile)
    records = {}
    try:
        for name in names:
            print(f"== {name}", flush=True)
            records[name] = {**PROBES, **RESEARCH}[name](board, lib)
    finally:
        if args.record:
            with open(args.record, "w") as out:
                json.dump({"target": "emulator", "profile": args.profile, "records": records}, out, indent=1)
    return 0 if lib.runner.summary() else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
