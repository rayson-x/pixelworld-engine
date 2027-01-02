#!/usr/bin/env python3
"""Run python3 world/layers.py from the checkout. Add --list for witnesses.

Count each ordered pair of functions once per kind, even inside a file.
Closures count towards the function that defines them. After review,
refresh the witness list with --pairs > world/calls.txt.
Map the owner of an impl, not the type of its receiver: e.g. an impl World
in water belongs to water. Compiler MIR includes closure bodies but not
calls through function pointers, trait objects or writes through fields.
A new file needs an entry in layers.txt. Move the limit down with its fix.
"""
import argparse
import collections
import json
from functools import lru_cache
from pathlib import Path
import re
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
MOVES = set("body liquid wind heat wet electric force".split())
CHANGES = {"material", "shape"}
LEVEL = dict(helper=0, stuff=1, state=2, act=4, run=5, test=-1)
LEVEL.update(dict.fromkeys(MOVES | CHANGES, 3))
DECL = re.compile(r"^\s*(?:pub(?:\([^)]*\))?\s+)?(?:(?:unsafe|const|async)\s+)*(fn|struct|enum)\s+(\w+)", re.M)
LOCATION = re.compile(r"<impl at (?:.*/)?world/src/([\w/]+)\.rs:(\d+):")
HEADER = re.compile(r"^(?:const )?fn (.*?)\(")
CALL = re.compile(r"^\s+_\d+ = (.+?)\(.*\) -> ")


def entries():
    files = {p.relative_to(HERE / "src").with_suffix("").as_posix(): p for p in (HERE / "src").rglob("*.rs")}
    limits, groups, methods, names = {}, {}, {}, collections.defaultdict(set)
    for n, line in enumerate((HERE / "layers.txt").read_text().splitlines(), 1):
        words = line.partition("#")[0].split()
        if not words:
            continue
        path, group, *extra = words
        if path == "limit":
            limits[group] = int(extra[0])
            continue
        if path in groups or path not in files or group not in LEVEL:
            raise ValueError(f"layers.txt line {n}: duplicate, unknown file or unknown role: {line}")
        groups[path] = group
        defined = set()
        for kind, name in DECL.findall(files[path].read_text()):
            if kind == "fn":
                defined.add(name)
            names[name].add(path)
        for item in extra:
            roles, functions = item.split("=")
            roles = frozenset(roles.split("+"))
            if not roles <= LEVEL.keys():
                raise ValueError(f"unknown role in {item}")
            for fn in functions.split(","):
                if fn not in defined or (path, fn) in methods:
                    raise ValueError(f"missing or repeated {path}::{fn}")
                methods[path, fn] = roles
    if files.keys() != groups.keys():
        raise ValueError(f"unassigned files: {sorted(files.keys() - groups.keys())}")
    if limits.keys() != {"upward", "across", "mixed"}:
        raise ValueError("expected three limits")
    unique = {k: next(iter(v)) for k, v in names.items() if len(v) == 1}
    return limits, groups, methods, unique


def mir():
    # Request unoptimised bodies: inlining obscures which module called which.
    meta = subprocess.check_output(["cargo", "metadata", "--no-deps", "--format-version=1"], cwd=ROOT)
    output = Path(json.loads(meta)["target_directory"]) / "world-layers.mir"
    subprocess.run(["cargo", "rustc", "--locked", "--quiet", "-p", "world", "--lib", "--",
                    "-Copt-level=0", f"--emit=mir={output}"], check=True, cwd=ROOT,
                   stdout=subprocess.DEVNULL)
    return output


def dependencies(stream, groups, methods, names):
    # rustc shortens unique paths such as Place::cap and share_heat.
    # Prefer the explicit source path of the impl when one is available.
    @lru_cache(maxsize=None)
    def source(path):
        return (HERE / "src" / (path + ".rs")).read_text().splitlines()

    @lru_cache(maxsize=None)
    def resolve(symbol):
        if "::_serde::" in symbol or symbol.startswith(("std::", "core::", "alloc::")):
            return None
        symbol = symbol.split("::{closure", 1)[0]
        origin = LOCATION.search(symbol)
        path = origin[1] if origin else None
        owner = ""
        if origin:
            line = source(path)[int(origin[2]) - 1]
            impl = re.search(r"\bimpl(?:<[^>]*>)?\s+(?:.*?\s+for\s+)?(?:\w+::)*(\w+)", line)
            if impl:
                owner = impl[1]
            symbol = symbol.split(">::", 1)[-1]
        elif "::<impl " in symbol:
            prefix, rest = symbol.split("::<impl ", 1)
            receiver, _, fn = rest.partition(">::")
            owner = receiver.split("<", 1)[0].split("::")[-1]
            symbol = prefix + "::" + fn
        symbol = re.sub(r"::<[^<>]*>::", "::", symbol)
        parts = symbol.partition("::<")[0].split("::")
        if not path:
            for i in range(len(parts) - 1, 0, -1):
                key = "/".join(parts[:i])
                if key in groups:
                    path = key
                    break
            if not path and (len(parts) == 1 or parts[0][:1].isupper()):
                path = names.get(parts[0])
        if path not in groups:
            return None
        fn = parts[-1]
        if not owner and len(parts) > 1 and parts[-2][:1].isupper():
            owner = parts[-2]
        label = f"{owner}::{fn}" if owner else fn
        return path, label, methods.get((path, fn), {groups[path]})

    caller = None
    links = {"upward": {}, "across": {}}
    seen = collections.defaultdict(set)
    edges = 0
    for line in stream:
        match = HEADER.match(line)
        if match:
            caller = resolve(match[1])
            if caller:
                if "test" in caller[2]:
                    raise ValueError(f"{caller[0]} marked test contains production code")
                seen[caller[0]].update(caller[2])
            continue
        if line.startswith("}"):
            caller = None
        if not caller or " -> " not in line:
            continue
        call = CALL.match(line)
        if not call:
            continue
        target = resolve(call[1])
        if not target or target[:2] == caller[:2]:
            continue
        edges += 1
        for a in caller[2]:
            for b in target[2]:
                if LEVEL[a] < LEVEL[b]:
                    kind = "upward"
                elif LEVEL[a] == LEVEL[b] == 3 and a != b:
                    kind = "across"
                else:
                    continue
                edge = (caller[:2], target[:2])
                example = f"{caller[0]}::{caller[1]} ({a}) -> {target[0]}::{target[1]} ({b})"
                links[kind][edge] = min(links[kind].get(edge, example), example)
    missing = {path for path, group in groups.items() if group != "test" and path not in seen}
    if not edges or missing:
        raise ValueError(f"incomplete MIR: check compiler output and mapping for {sorted(missing)}")
    links["mixed"] = {path: f"{path}.rs: {', '.join(sorted(roles & (MOVES | CHANGES)))}"
                      for path, roles in seen.items() if roles & MOVES and roles & CHANGES}
    return links


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="show all classified function pairs")
    parser.add_argument("--pairs", action="store_true", help="print a sorted inventory for review")
    args = parser.parse_args()
    limits, groups, methods, names = entries()
    with mir().open(encoding="utf-8") as stream:
        found = dependencies(stream, groups, methods, names)
    if args.pairs:
        for kind, links in found.items():
            for line in sorted(links.values()):
                print(kind, line)
        return 0
    previous = set((HERE / "calls.txt").read_text().splitlines())
    failed = False
    for kind, links in found.items():
        over = len(links) > limits[kind]
        print(f"{kind:8} {len(links):4}  limit {limits[kind]:4}  {'increased' if over else 'ok'}")
        if args.list or over:
            for example in sorted(links.values()):
                if args.list or f"{kind} {example}" not in previous:
                    print("  ", example)
        failed |= over
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
