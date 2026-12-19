"""Lab 43.1: a requirements traceability matrix for the book's three drones.

The design log (design/reference-drones.md) holds every requirement the book has set,
each with the chapter that set it and a "Verified by" column; the chapter reads R1 to
R295 (UP_TO). This lab reads it the way a systems engineer reads a project's
requirements database:

  1  which drone and which level of the V each requirement belongs to;
  2  the verification method or methods (test, analysis, inspection, demonstration,
     the four of NASA's handbook), found from words in "Verified by";
  3  what is already done in the book (analysis, simulation, a lab), what still
     waits for the real drone (bench, flight test), and what can only be shown by
     records kept in service (logs, FRACAS, pre-flight checks);
  4  the links between requirements ("replaces R22", "refines R16") and the ones
     most often cited by others: where a change would spread (impact analysis);
  5  requirements that still lean on an ASSUMED number.

The method words are a first pass, the way a tool pre-fills a matrix: a person
reads every row before it goes into a review. Writes results/trace.json and
results/rtm.csv (the matrix itself).

    tools/venv/bin/python labs/ch43/trace.py
"""
import csv
import json
import re
from collections import Counter, defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
LOG = HERE.parents[1] / "design" / "reference-drones.md"
# The chapter reads the requirements set before it (Chapters 1 to 42); set None to
# include the rows added since (R296 onwards).
UP_TO = 295
RES = HERE / "results"

# Level of the V for the chapter that set a requirement (our judgement):
# mission and legal needs at the top, then the system, then subsystems,
# then the components and software units at the bottom of the V.
LEVEL = {
    "mission": {1, 2, 38, 41, 42},
    "system": {3, 4, 5, 8, 14, 20, 31, 36, 37, 39, 40},
    "subsystem": {6, 7, 9, 10, 11, 12, 13, 23, 24, 25, 27, 28, 29, 30, 32, 33,
                  34, 35},
    "component": {15, 16, 17, 18, 19, 21, 22, 26},
}
# Words in "Verified by" that point to each method (first match wins per word).
METHOD_WORDS = {
    "test": r"\btest|bench|flight|stand|drop|measur|on the real|real board|"
            r"thrust|tachomet|rig\b|field|scope|logic analyser|clamp meter",
    "analysis": r"\blab \d|labs? \d|\bwe \d|worked example|model|analys|sitl|"
                r"\bhitl|simulat|calculat|check_|\.py|xfoil|fea\b|fmea|tree",
    "inspection": r"inspect|review|checklist|record|weigh|audit|procedure|"
                  r"photo|log book|logbook|card|label|register|document",
    "demonstration": r"demonstrat|rehears|drill|walk-?through|timed|swap",
}
# Where the evidence comes from. Hardware: the real drone on the bench or in the
# air (Chapters 39 and 40 are the book's bench and flight-test chapters). In
# service: records kept while the drone works. Otherwise: done in the book.
HARDWARE = (r"\breal\b|bench|\bCh 39|\bCh 40|\bCh 44|flight test|test flight|"
            r"first (flight|mission)|on the day|field|stand\b|drop|\brig\b|"
            r"tachomet|scope|clamp|balancer|\bscale\b|timed|tether|thrust|"
            r"build (log|review|check)|harness|joint")
IN_SERVICE = (r"each flight|every flight|before (every|each)|after (any|each|every)|"
              r"monthly|yearly|post-flight|fracas|maintenance|in service|"
              r"log ?book|records\b|per flight|every job|each job")
LINK = re.compile(r"(replaces|refines|updates|extends|supersedes|closes)\s+"
                  r"(?:R\d+'s\s+)?(R\d+)", re.I)
REF = re.compile(r"\bR(\d{1,3})\b")


def cells(line):
    """Cells of one markdown table row; '\\|' inside a cell is kept."""
    parts = re.split(r"(?<!\\)\|", line.strip())[1:-1]
    return [p.strip().replace("\\|", "|") for p in parts]


def read_log(text=None):
    """Every requirement row with its drone, chapter and section heading."""
    text = text if text is not None else LOG.read_text()
    rows, drone, chap, head = [], "RD-2", 0, ""
    for line in text.splitlines():
        if line.startswith("### "):
            head = line[4:].strip()
            m = re.search(r"\(Ch (\d+)", head)
            chap = int(m.group(1)) if m else chap
            drone = ("RD-1" if "RD-1" in head else
                     "RD-3" if "RD-3" in head else "RD-2")
            continue
        if line.startswith("## "):
            drone = ("RD-1" if "RD-1" in line else
                     "RD-3" if "RD-3" in line else "RD-2")
        m = re.match(r"\|\s*R(\d+)\s*\|", line)
        if not m:
            continue
        c = cells(line)
        req, why, ver = (c[1], "", c[2]) if len(c) == 3 else (c[1], c[2], c[3])
        rows.append(dict(id=int(m.group(1)), drone=drone, ch=chap, head=head,
                         req=req, why=why, ver=ver))
    return [r for r in rows if UP_TO is None or r["id"] <= UP_TO]


def level(ch):
    return next((k for k, v in LEVEL.items() if ch in v), "system")


def methods(ver):
    v = ver.lower()
    found = [k for k, pat in METHOD_WORDS.items() if re.search(pat, v)]
    if not found and re.search(r"\bch \d", v):
        found = ["analysis"]          # "Ch 5, Ch 14": shown by a chapter's working
    return found or ["inspection"]


def status(ver):
    """'hardware', 'in service' or 'in book' (see HARDWARE, IN_SERVICE)."""
    if re.search(HARDWARE, ver, re.I):
        return "hardware"
    if re.search(IN_SERVICE, ver, re.I):
        return "in service"
    return "in book"


def matrix(rows):
    out = []
    for r in rows:
        refs = sorted({int(x) for x in REF.findall(r["req"] + " " + r["why"])
                       if int(x) != r["id"]})
        links = [(k.lower(), int(t[1:])) for k, t in LINK.findall(r["req"])]
        out.append(dict(r, level=level(r["ch"]), methods=methods(r["ver"]),
                        status=status(r["ver"]), refs=refs, links=links,
                        assumed="ASSUMED" in (r["req"] + r["why"])))
    return out


def impact(rtm, rid):
    """Every requirement that cites rid, directly or through others."""
    cited_by = defaultdict(set)
    for r in rtm:
        for x in r["refs"]:
            cited_by[x].add(r["id"])
    seen, todo = set(), [rid]
    while todo:
        for y in cited_by[todo.pop()]:
            if y not in seen:
                seen.add(y)
                todo.append(y)
    return sorted(seen)


def summary(rtm):
    s = dict(n=len(rtm))
    s["by_drone"] = dict(Counter(r["drone"] for r in rtm))
    s["by_level"] = dict(Counter(r["level"] for r in rtm))
    s["by_method"] = dict(Counter(m for r in rtm for m in r["methods"]))
    s["n_methods"] = dict(Counter(len(r["methods"]) for r in rtm))
    s["by_status"] = dict(Counter(r["status"] for r in rtm))
    by_d = defaultdict(Counter)
    for r in rtm:
        by_d[r["drone"]][r["status"]] += 1
    s["status_by_drone"] = {k: dict(v) for k, v in by_d.items()}
    s["per_chapter"] = dict(sorted(Counter(r["ch"] for r in rtm).items()))
    cum, tot = [], 0
    for ch in range(1, 44):
        tot += s["per_chapter"].get(ch, 0)
        cum.append(tot)
    s["cumulative"] = cum
    links = [(r["id"], k, t) for r in rtm for k, t in r["links"]]
    s["links"] = len(links)
    s["link_kinds"] = dict(Counter(k for _, k, _ in links))
    s["superseded"] = sorted({t for _, k, t in links
                              if k in ("replaces", "supersedes")})
    cites = Counter(x for r in rtm for x in r["refs"])
    s["most_cited"] = cites.most_common(8)
    s["uncited_and_citing_none"] = sum(
        1 for r in rtm if not r["refs"] and cites[r["id"]] == 0)
    s["assumed"] = [r["id"] for r in rtm if r["assumed"]]
    for rid in (1, 72, 35):
        s[f"impact_R{rid}"] = impact(rtm, rid)
    return s


def write_csv(rtm, path):
    with path.open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["id", "drone", "chapter", "level", "methods", "status",
                    "cites", "requirement", "verified_by"])
        for r in rtm:
            w.writerow([f"R{r['id']}", r["drone"], r["ch"], r["level"],
                        "+".join(r["methods"]), r["status"],
                        " ".join(f"R{x}" for x in r["refs"]),
                        r["req"][:160], r["ver"]])


def main():
    rtm = matrix(read_log())
    assert [r["id"] for r in sorted(rtm, key=lambda r: r["id"])] == list(
        range(1, len(rtm) + 1)), "IDs must run R1..Rn with no gaps"
    s = summary(rtm)
    RES.mkdir(exist_ok=True)
    write_csv(sorted(rtm, key=lambda r: r["id"]), RES / "rtm.csv")
    examples = {f"R{r['id']}": dict(ver=r["ver"], methods=r["methods"],
                                    status=r["status"])
                for r in rtm if r["id"] in (1, 10, 23, 72, 74, 139, 286, 290)}
    s["examples"] = examples
    (RES / "trace.json").write_text(json.dumps(s, indent=1))
    print(f"{s['n']} requirements: {s['by_drone']}")
    print("by level:", s["by_level"])
    print("by method:", s["by_method"], "| methods per row:", s["n_methods"])
    print("status:", s["by_status"], s["status_by_drone"])
    print(f"links {s['links']} {s['link_kinds']}; superseded {s['superseded']}")
    print("most cited:", s["most_cited"])
    print("ASSUMED in", len(s["assumed"]), "rows")
    for rid in (1, 72, 35):
        print(f"a change to R{rid} reaches", len(s[f"impact_R{rid}"]), "rows")


if __name__ == "__main__":
    main()
