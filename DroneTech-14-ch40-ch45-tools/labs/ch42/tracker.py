"""Lab 42.6: keeping a chapter of rules true after it is printed.

Every legal fact in this chapter has a source and a date it was read. Some facts expire
on a known date (a rule comes into force), some go stale (counts of pilots and drones),
some wait on an event (a draft Bill, a BVLOS framework). This lab keeps them in one
table and answers two questions for any day: what must be read again, and what has
changed since the chapter was written? It also fits the growth of remote pilot
certificates to show how quickly a published count goes out of date.

    tools/venv/bin/python labs/ch42/tracker.py [YYYY-MM-DD]

Writes results/tracker.json (the default day is 18 December 2026, when it was written).
"""
import json
import sys
from datetime import date, timedelta
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
WRITTEN = date(2026, 12, 18)
STALE_DAYS = dict(count=90, law=180, status=30)

# id, statement, kind, read on, source, watch date or None
FACTS = [
    ("rules", "Drone Rules, 2021 with amendments of 2022, 2023 and 2024 are in force",
     "law", date(2026, 12, 18), "MoCA SDIT page (updated 15 Dec 2026)", None),
    ("act", "Bharatiya Vayuyan Adhiniyam, 2024 in force since 1 Jan 2025; s.43(2) keeps "
     "rules made under the 1934 Act", "law", date(2026, 12, 18), "PRS text; India Code",
     None),
    ("bvn", "Bharatiya Vayuyan Niyam, 2026 replaces the Aircraft Rules, 1937 (rule 2(2) "
     "of the Drone Rules names the 1937 rules)", "law", date(2026, 12, 18),
     "PIB factsheet", date(2027, 1, 1)),
    ("bill", "Civil Drone (Promotion and Regulation) Bill, 2025 is a draft",
     "status", date(2026, 12, 18), "MoCA PDF; secondary status reports", None),
    ("bvlos", "No BVLOS framework notified; RPCs do not cover BVLOS", "status",
     date(2026, 12, 18), "DGCA public notice 4 Jul 2026 (as reported)", None),
    ("rpc", "39,890 remote pilot certificates (Feb 2026)", "count", date(2026, 2, 17),
     "PIB backgrounder", None),
    ("rpto", "244 RPTOs (Feb 2026)", "count", date(2026, 2, 17), "PIB backgrounder",
     None),
    ("uin", "38,575 drones with a UIN (9 Feb 2026)", "count", date(2026, 2, 9),
     "PIB backgrounder", None),
    ("tc", "70 UAS models type certified (Jul 2024)", "count", date(2024, 7, 22),
     "PIB, Rajya Sabha reply", None),
    ("gst", "GST on drones 5 % since Sep 2025", "law", date(2026, 2, 17),
     "PIB backgrounder", None),
    ("dpdp", "DPDP Rules, 2025: notice, consent, security and breach duties apply",
     "law", date(2026, 12, 18), "PIB 14 Nov 2025", date(2027, 5, 13)),
    ("import", "Import of drones prohibited except R&D, defence, security; parts free",
     "law", date(2026, 12, 18), "PIB 14 Dec 2023; DGFT 54/2015-2020", None),
    ("cibrc", "Interim approval for drone spraying of registered pesticides",
     "status", date(2026, 12, 18), "Business Standard 26 Apr 2024 (to 18 Apr 2025)",
     None),
    ("part108", "FAA Part 108 (BVLOS) not final", "status", date(2026, 12, 14),
     "trade press", None),
    ("uk-c1", "UK accepts EU C1 drones until 31 Dec 2027", "law", date(2026, 12, 18),
     "UK CAA Drone Code", date(2028, 1, 1)),
    ("uk-rid", "UK remote ID for unmarked camera drones of 100 g or more", "law",
     date(2026, 12, 18), "UK CAA", date(2028, 1, 1)),
    ("icao", "ICAO Annex 6 Part IV (RPAS, IFR) applicable", "law", date(2026, 12, 18),
     "ICAO slides", date(2026, 11, 26)),
]


def due(today):
    rows = []
    for fid, text, kind, read, src, watch in FACTS:
        age = (today - read).days
        reasons = []
        lim = STALE_DAYS[kind]
        if age > lim:
            reasons.append(f"read {age} days ago (limit {lim} for {kind})")
        if watch and read < watch <= today:
            reasons.append(f"changed on {watch.isoformat()}")
        elif watch and today < watch <= today + timedelta(days=60):
            reasons.append(f"changes on {watch.isoformat()}")
        rows.append(dict(id=fid, text=text, kind=kind, read=read.isoformat(), source=src,
                         watch=watch.isoformat() if watch else None, age_days=age,
                         recheck=bool(reasons), why=reasons))
    return rows


def rpc_trend():
    """Remote pilot certificates: 16,000 on 22 Jul 2024 (Rajya Sabha reply) and 39,890
    in Feb 2026 (PIB, 17 Feb 2026). A straight line through them, for illustration."""
    d0, n0, d1, n1 = date(2024, 7, 22), 16_000, date(2026, 2, 17), 39_890
    per_day = (n1 - n0) / (d1 - d0).days
    at = lambda d: round(n1 + per_day * (d - d1).days)
    return dict(per_month=round(per_day * 30.44), days=(d1 - d0).days,
                at_2026_10_17=at(date(2026, 10, 17)), at_2026_12_18=at(WRITTEN),
                claimed_2026_10_17=54_156,       # a careers website; no official source
                rpto_per_month=round((244 - 116) / ((d1 - d0).days / 30.44), 1))


def main():
    today = date.fromisoformat(sys.argv[1]) if len(sys.argv) > 1 else WRITTEN
    RES.mkdir(exist_ok=True)
    rows = due(today)
    print(f"On {today}: {sum(r['recheck'] for r in rows)} of {len(rows)} facts to read "
          f"again")
    for r in rows:
        if r["recheck"]:
            print(f"  {r['id']:<8} {r['text'][:58]:<58} {'; '.join(r['why'])}")
    tr = rpc_trend()
    print(f"RPC trend: {tr['per_month']:,} a month over {tr['days']} days; line gives "
          f"{tr['at_2026_10_17']:,} on 17 Oct 2026 (claimed {tr['claimed_2026_10_17']:,}, "
          f"unverified) and {tr['at_2026_12_18']:,} on 18 Dec 2026; RPTOs "
          f"+{tr['rpto_per_month']} a month")
    later = due(date(2027, 6, 1))
    print(f"On 2027-06-01: {sum(r['recheck'] for r in later)} of {len(later)} to read again")
    json.dump(dict(today=today.isoformat(), facts=rows, trend=tr,
                   on_2027_06_01=[r["id"] for r in later if r["recheck"]]),
              open(RES / "tracker.json", "w"), indent=1)
    print("wrote results/tracker.json")


if __name__ == "__main__":
    main()
