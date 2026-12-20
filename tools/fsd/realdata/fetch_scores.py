#!/usr/bin/env python3
"""Downloads every played BioBuzz match's score breakdown from FTCScout's public API, one row
per alliance per match, so the simulator can be checked against how real matches go.

    python3 fetch_scores.py --out scores.csv
"""
import argparse
import csv
import json
import time
import urllib.request

API = "https://api.ftcscout.org/graphql"
SEASON = 2026
FIELDS = ["autoLeavePoints", "autoParkPoints", "autoHiveTips", "autoHivePoints", "dcHiveTips",
          "dcHivePollenNectar", "dcHivePoints", "dcFlowerPoints", "dcGardenPollenNectar", "dcGardenPoints",
          "dcParkPoints", "tips", "autoPoints", "dcPoints", "minorsCommitted", "majorsCommitted",
          "penaltyPointsCommitted", "penaltyPointsByOpp", "totalPointsNp", "totalPoints"]


def ask(query, tries=4):
    body = json.dumps({"query": query}).encode()
    for k in range(tries):
        try:
            req = urllib.request.Request(API, body, {"content-type": "application/json",
                                                     "user-agent": "ftc-fsd-sim-calibration"})
            with urllib.request.urlopen(req, timeout=60) as r:
                out = json.load(r)
            if "errors" in out:
                raise RuntimeError(out["errors"][0].get("message"))
            return out["data"]
        except Exception as e:  # network hiccup or rate limit: wait and retry
            if k == tries - 1:
                raise
            print(f"  retrying after: {e}")
            time.sleep(5 * (k + 1))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", default="scores.csv")
    a = p.parse_args()
    events = ask(f"{{ eventsSearch(season: {SEASON}, hasMatches: true, limit: 5000) {{ code name type }} }}")
    events = events["eventsSearch"]
    print(f"{len(events)} events with matches")
    alliance = " ".join(FIELDS)
    rows = 0
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["event", "event_type", "match", "level", "alliance"] + FIELDS + ["opp_totalPoints"])
        for i, ev in enumerate(events):
            q = (f'{{ eventByCode(season: {SEASON}, code: "{ev["code"]}") {{ matches {{ id tournamentLevel '
                 f'scores {{ ... on MatchScores{SEASON} {{ red {{ {alliance} }} blue {{ {alliance} }} }} }} }} }} }}')
            try:
                data = ask(q)["eventByCode"]
            except Exception as e:
                print(f"  skipped {ev['code']}: {e}")
                continue
            for m in (data or {}).get("matches", []):
                s = m.get("scores")
                if not s or not s.get("red"):
                    continue
                for side, other in (("red", "blue"), ("blue", "red")):
                    al = s[side]
                    w.writerow([ev["code"], ev["type"], m["id"], m["tournamentLevel"], side]
                               + [al.get(k) for k in FIELDS] + [s[other].get("totalPoints")])
                    rows += 1
            if i % 25 == 0:
                print(f"{i + 1}/{len(events)} events, {rows} alliance rows")
            time.sleep(0.2)
    print(f"done: {rows} alliance rows -> {a.out}")


if __name__ == "__main__":
    main()
