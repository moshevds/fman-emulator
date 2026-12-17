"""Compare two conformance records (board and emulator): python3 -m conformance.compare A.json B.json

Prints every probe and key whose values differ (keys starting with "t_" are times and "x_" are
values that differ by nature, such as internal buffer addresses; both are skipped); exits 1 if
any differ or a probe is missing from one side.
"""
import json
import sys


def flatten(value, prefix=""):
    if isinstance(value, dict):
        for key in sorted(value):
            yield from flatten(value[key], f"{prefix}.{key}" if prefix else str(key))
    elif isinstance(value, list):
        for index, item in enumerate(value):
            yield from flatten(item, f"{prefix}[{index}]")
    else:
        yield prefix, value


def show(v):
    return hex(v) if isinstance(v, int) and not isinstance(v, bool) else repr(v)


def compare(a, b):
    differences = 0
    ra, rb = a["records"], b["records"]
    for probe in sorted(set(ra) | set(rb)):
        if probe not in ra or probe not in rb:
            print(f"{probe}: only in {a['target'] if probe in ra else b['target']}")
            differences += 1
            continue
        fa = {k: v for k, v in flatten(ra[probe])
              if not any(part.startswith(("t_", "x_")) for part in k.split("."))}
        fb = {k: v for k, v in flatten(rb[probe])
              if not any(part.startswith(("t_", "x_")) for part in k.split("."))}
        for key in sorted(set(fa) | set(fb)):
            if fa.get(key, "<absent>") != fb.get(key, "<absent>"):
                print(f"{probe}: {key}: {a['target']} {show(fa.get(key, '<absent>'))}, "
                      f"{b['target']} {show(fb.get(key, '<absent>'))}")
                differences += 1
        if not any(True for k in set(fa) | set(fb) if fa.get(k, "<absent>") != fb.get(k, "<absent>")):
            print(f"{probe}: identical ({len(fa)} values)")
    return differences


def main(argv):
    if len(argv) != 2:
        raise SystemExit(__doc__)
    a, b = (json.load(open(path)) for path in argv)
    return 1 if compare(a, b) else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
