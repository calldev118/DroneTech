"""Tiny reader and writer for KiCad's s-expression files (.kicad_sym, .kicad_sch).

A list stands for "( ... )". An atom is a Sym (a bare word such as `pin`) or a
Str (a quoted string such as "R1"). Numbers are kept as Sym text, so nothing
is rounded when a file is read and written back.
"""
import re


class Sym(str):
    """A bare word: kicad_sch, pin, 1.27, yes ..."""


class Str(str):
    """A quoted string: "Device:R", "10k" ..."""


_TOKEN = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')


def loads(text):
    stack, out, pos = [], None, 0
    while True:
        m = _TOKEN.match(text, pos)
        if not m or m.end() == pos:
            break
        pos = m.end()
        if m.group(1):
            stack.append([])
        elif m.group(2):
            done = stack.pop()
            if stack:
                stack[-1].append(done)
            else:
                out = done
        elif m.group(3) is not None:
            stack[-1].append(Str(m.group(3).replace("\\n", "\n").replace('\\"', '"').replace("\\\\", "\\")))
        else:
            stack[-1].append(Sym(m.group(4)))
    return out


def _atom(a):
    if isinstance(a, Str):
        return '"' + a.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n") + '"'
    if isinstance(a, float):
        s = f"{a:.4f}".rstrip("0").rstrip(".")
        return "0" if s in ("-0", "") else s
    return str(a)


def dumps(node, depth=0):
    """Write a node; short lists stay on one line, long ones are indented."""
    if not isinstance(node, list):
        return _atom(node)
    flat = "(" + " ".join(dumps(n, depth + 1) for n in node) + ")"
    if len(flat) < 90 and "\n" not in flat:
        return flat
    tab = "\t" * (depth + 1)
    head = [n for n in node[:2] if not isinstance(n, list)]
    rest = node[len(head):]
    s = "(" + " ".join(_atom(h) for h in head)
    for n in rest:
        s += "\n" + tab + dumps(n, depth + 1)
    return s + "\n" + "\t" * depth + ")"


def find(node, key):
    """First child list whose head is `key`."""
    for n in node:
        if isinstance(n, list) and n and n[0] == key:
            return n
    return None


def findall(node, key):
    return [n for n in node if isinstance(n, list) and n and n[0] == key]
