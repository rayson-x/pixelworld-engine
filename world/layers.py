#!/usr/bin/env python3
"""Run python3 world/layers.py from the checkout. Add --list to see every one.

What is counted, each against its limit in layers.txt, which only goes down:
  upward   a function of a lower layer calls one of a higher
  across   a function of one box of rules calls one of another
  mixed    a file holds rules that move and rules that change
  gravity  the pull of the earth is written out as a number
  warmth   a function outside place.rs sets the temperature of a place itself
  unsaved  a field is marked to be left out of a save
  things, ground, bodies, holds, air, gas, spray
           a box, other than the state itself, changes this part of the world

Count each ordered pair of functions once per kind, even inside a file.
Closures count towards the function that defines them. Map the owner of an
impl, not the type of its receiver: e.g. an impl World in water belongs to
water. Compiler MIR includes closure bodies but not calls through function
pointers or trait objects. Whoever writes a part of the world, or has it in
hand so that it can, changes it.

A new file needs an entry in layers.txt. Move the limit down with its fix, and
refresh the list of what there is with --pairs > world/calls.txt.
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
# The parts of the world, and the type of each.
PARTS = dict(things="Things", ground="Ground", bodies="Bodies", holds="Holds", air="Air", gas="Gas",
             spray="Vec<spray::Spray>")
KINDS = ["upward", "across", "mixed", "gravity", "warmth", "unsaved", *PARTS]
DECL = re.compile(r"^\s*(?:pub(?:\([^)]*\))?\s+)?(?:(?:unsafe|const|async)\s+)*(fn|struct|enum)\s+(\w+)", re.M)
FIELD = re.compile(r"^\s*(?:pub(?:\([^)]*\))?\s+)?(\w+)\s*:", re.M)
IMPL = re.compile(r"\bimpl(?:<[^>]*>)?\s+(?:.*?\s+for\s+)?(?:\w+::)*(\w+)")
ITEM = re.compile(r"\s{0,4}(?:pub(?:\([^)]*\))?\s+)?(?:const\s+)?(?:fn|struct|const|static)\s+(\w+)")
PULL = re.compile(r"(?<![\w.])(?:9\.8\d*|0\.0098\d*)")
LOCATION = re.compile(r"<impl at (?:.*/)?world/src/([\w/]+)\.rs:(\d+):")
HEADER = re.compile(r"^(?:const )?fn (.*?)\(")
TYPED = re.compile(r"\b(_\d+): ([^,;)]+)")
CALL = re.compile(r"^\s+_\d+ = (.+?)\(.*\) -> ")
WRITE = re.compile(r"^\s+(?:(\(.+?) = |_\d+ = &(?:raw )?mut (\(.+\));)")


def entries():
    files = {p.relative_to(HERE / "src").with_suffix("").as_posix(): p for p in (HERE / "src").rglob("*.rs")}
    limits, groups, methods, names = {}, {}, {}, collections.defaultdict(set)
    text = re.sub(r" *#.*", "", (HERE / "layers.txt").read_text())
    for line in re.sub(r"\n +", " ", text).splitlines():
        if not line.strip():
            continue
        path, group, *extra = line.split()
        if path == "limit":
            limits[group] = int(extra[0])
            continue
        if path in groups or path not in files or group not in LEVEL:
            raise ValueError(f"layers.txt: duplicate, unknown file or unknown role: {line}")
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
                if fn.split("::")[-1] not in defined or (path, fn) in methods:
                    raise ValueError(f"missing or repeated {path}::{fn}")
                methods[path, fn] = roles
    if files.keys() != groups.keys():
        raise ValueError(f"unassigned files: {sorted(files.keys() - groups.keys())}")
    if limits.keys() != set(KINDS):
        raise ValueError(f"expected a limit for each of {', '.join(KINDS)}")
    unique = {k: next(iter(v)) for k, v in names.items() if len(v) == 1}
    return limits, groups, methods, unique


@lru_cache(maxsize=None)
def source(path):
    return (HERE / "src" / (path + ".rs")).read_text().splitlines()


def fields(path, name):
    """The fields of a struct in the order the compiler numbers them."""
    body = re.search(rf"^pub struct {name} {{$(.*?)^}}", "\n".join(source(path)), re.M | re.S)[1]
    return FIELD.findall(re.sub(r"//.*", "", body))


def written(groups):
    """What the source says outright."""
    found = {"gravity": {}, "unsaved": {}}
    for path in sorted(p for p, group in groups.items() if group != "test"):
        owner, about, left_out, tests = "", "", False, None
        for line in source(path):
            code = line.partition("//")[0].rstrip()
            deep = len(code) - len(code.lstrip())
            if tests is None and code.strip() == "#[cfg(test)]":
                tests = deep
            if tests is not None:
                tests = None if code == " " * tests + "}" else tests
                continue
            if deep == 0 and code:
                owner = IMPL.match(code)[1] + "::" if IMPL.match(code) else ""
            if match := ITEM.match(code):
                about = owner + match[1]
            if left_out and (match := FIELD.match(code)):
                found["unsaved"][path, about, match[1]] = f"{path}::{about}.{match[1]}"
            left_out = "serde(skip" in code
            for _ in PULL.findall(code):
                n = 1 + sum(key[:2] == (path, about) for key in found["gravity"])
                found["gravity"][path, about, n] = f"{path}::{about}" + f" ({n})" * (n > 1)
    return found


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
    def resolve(symbol):
        if "::_serde::" in symbol or symbol.startswith(("std::", "core::", "alloc::")):
            return None
        symbol = symbol.split("::{closure", 1)[0]
        origin = LOCATION.search(symbol)
        path = origin[1] if origin else None
        owner = ""
        if origin:
            impl = IMPL.search(source(path)[int(origin[2]) - 1])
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
        return path, label, methods.get((path, label)) or methods.get((path, fn)) or {groups[path]}

    numbered = dict(enumerate(fields("lib", "World")))
    warm = str(fields("place", "Place").index("temp"))
    parts = {re.sub(r"\w+::", "", kind): part for part, kind in PARTS.items()}
    links = {"upward": {}, "across": {}, "warmth": {}}
    hands = {part: collections.defaultdict(set) for part in PARTS}
    seen = collections.defaultdict(set)
    edges = 0
    caller, worlds, places = None, set(), set()
    for line in stream:
        match = HEADER.match(line)
        if match:
            caller, worlds, places = resolve(match[1]), set(), set()
            if caller:
                if "test" in caller[2]:
                    raise ValueError(f"{caller[0]} marked test contains production code")
                seen[caller[0]].update(caller[2])
        elif line.startswith("}"):
            caller = None
        if not caller:
            continue
        here = f"{caller[0]}::{caller[1]}"

        def changes(part):
            if part in PARTS:
                for role in caller[2] - {"state", "helper", "stuff"}:
                    hands[part][role].add(here)

        if match or line.lstrip().startswith("let "):
            for local, kind in TYPED.findall(line):
                kind = re.sub(r"\b[a-z_]\w*::", "", kind)
                if kind.startswith("&mut "):
                    changes(parts.get(kind[5:]))
                if kind == "&mut World":
                    worlds.add(local)
                if re.match(r"(?:&mut |\*(?:const|mut) )?\[?Place\b", kind):
                    places.add(local)
            continue
        write = WRITE.match(line)
        if write:
            where = write[1] or write[2]
            for local, n in re.findall(r"\(\*(_\d+)\)\.(\d+): ", where):
                if local in worlds:
                    changes(numbered.get(int(n)))
            own = re.fullmatch(rf"\((.*)\.{warm}: f32\)", where)
            if own and caller[0] != "place":
                base = re.fullmatch(r"\(?\*?(_\d+)\)?(?:\[.*\])?", own[1])
                if base and base[1] in places or re.search(r": (?:&mut )?(?:place::)?Place\)+$", own[1]):
                    links["warmth"][caller[:2]] = here
        if " -> " not in line:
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
                example = f"{here} ({a}) -> {target[0]}::{target[1]} ({b})"
                links[kind][edge] = min(links[kind].get(edge, example), example)
    missing = {path for path, group in groups.items() if group != "test" and path not in seen}
    if not edges or missing:
        raise ValueError(f"incomplete MIR: check compiler output and mapping for {sorted(missing)}")
    links["mixed"] = {path: f"{path}.rs: {', '.join(sorted(roles & (MOVES | CHANGES)))}"
                      for path, roles in seen.items() if roles & MOVES and roles & CHANGES}
    links |= {part: {role: role for role in roles} for part, roles in hands.items()}
    return links, hands


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--list", action="store_true", help="show every one of all kinds")
    parser.add_argument("--pairs", action="store_true", help="print a sorted inventory for review")
    parser.add_argument("--mir", type=Path, help="read this compiler output instead of building it")
    args = parser.parse_args()
    limits, groups, methods, names = entries()
    with (args.mir or mir()).open(encoding="utf-8") as stream:
        found, hands = dependencies(stream, groups, methods, names)
    found |= written(groups)
    if args.pairs:
        for kind in KINDS:
            for line in sorted(found[kind].values()):
                print(kind, line)
        return 0
    previous = set((HERE / "calls.txt").read_text().splitlines())
    failed = False
    for kind in KINDS:
        links, limit = found[kind], limits[kind]
        over = len(links) > limit
        files = {fn.partition("::")[0] for fns in hands[kind].values() for fn in fns} if kind in hands else ()
        print(f"{kind:8} {len(links):4}  limit {limit:4}  "
              + ("increased" if over else "ok" if len(links) == limit else "less: move the limit down")
              + (f"   in {len(files)} files" if files else ""))
        for example in sorted(links.values()):
            if args.list or over and f"{kind} {example}" not in previous:
                print("  ", example, *(["by", ", ".join(sorted(hands[kind][example]))] if kind in hands else []))
        failed |= over
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
