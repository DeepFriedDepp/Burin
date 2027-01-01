"""Import the Makera bit library from the LOCAL Makera Studio install into our tool format.

Reads %APPDATA%/MakeraStudio/makera_library.db (SQLite, opened read-only) and writes
inputs/makera_library.json (git-ignored: Makera's data is never committed).
Run it again whenever Makera Studio updates its library.

Each bit becomes one entry in our tool-library schema (see data/tool_library.json):
  id "mk_<Makera g_ID>", makera_id, name, type, tip_diameter, shank_diameter, cutting_length,
  included_angle_deg / corner_radius / thread fields where relevant, metal (bool),
  presets: {material name: {rpm, feed, plunge_feed, stepdown, stepover, stepover_percent, coolant}}
Stick-out is NOT in Makera's library (empty for every bit): measure it and put it in
data/tool_library.json under the same makera_id; z1cam overlays measured data on top.

Usage: python tools/import_makera_library.py [--db PATH] [--out inputs/makera_library.json]
"""
import argparse
import json
import os
import sqlite3
import sys

# Makera cutterCategoryId -> our cutter type (determined from the bit names and geometry columns)
CATEGORY = {0: "ball", 1: "flat", 2: "chamfer", 3: "vbit", 5: "drill", 6: "thread_mill", 7: "tapered_ball"}


def num(v):
    if v is None or v == "":
        return None
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--db", default=os.path.expanduser("~/AppData/Roaming/MakeraStudio/makera_library.db"))
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--out", default=os.path.join(here, "..", "inputs", "makera_library.json"))
    a = ap.parse_args()
    if not os.path.exists(a.db):
        sys.exit(f"Makera library not found: {a.db}")
    con = sqlite3.connect(f"file:{a.db}?mode=ro", uri=True)
    cur = con.cursor()
    materials = {mid: name for mid, name in cur.execute("select materialID, materialSubcategoryName from t_MaterialList")}
    presets = {}
    for (cid, mid, rpm, feed, plunge, sd, so, sop, cool) in cur.execute(
            "select cutterID, materialId, spindleSpeed, feedRate, plungeFeedRate, stepDown, stepOver, stepOverPercent, coolant "
            "from t_MakeraCutterProperties"):
        presets.setdefault(cid, {})[materials.get(mid, mid)] = {
            "rpm": num(rpm), "feed": num(feed), "plunge_feed": num(plunge), "stepdown": num(sd),
            "stepover": num(so), "stepover_percent": num(sop), "coolant": bool(cool)}
    machines = [dict(zip(["model", "range_x", "range_y", "range_z", "max_feed", "max_rpm", "id"], r)) for r in cur.execute(
        "select model, range_x, range_y, range_z, maxFeedRate, maxRPM, g_ID from t_MachineType")]
    tools, skipped = [], []
    # tool groups (two levels: e.g. "Flat End" / "Corn Bits"), for the Tool Library tree
    groups = {gid: (name, parent) for gid, name, parent in cur.execute("select cutterGroupid, name, parentId from t_MakeraCutterGroup")}

    def group_path(gid):
        path, seen = [], set()
        while gid and gid in groups and gid not in seen:
            seen.add(gid)
            name, parent = groups[gid]
            path.insert(0, name)
            gid = parent
        return path

    cols = ("cutterId, groupId, cutterNumber, cutterName, cutterCategoryId, cutterDiameter, cutterShoulderLength, cutterFluteLength, cutterMaxDiameter, "
            "cutterTipDiameter, cutterCornerRadius, cutterAngle, cutterHalfAngle, threadSpecification, pitch, threadAngle, "
            "drillDiameter, metalDuty, g_ID")
    for r in cur.execute(f"select {cols} from t_MakeraCutterList order by cutterCategoryId, cutterName"):
        (cid, grp, number, name, cat, shank, shoulder, flute, maxd, tip, corner, angle, half, tspec, pitch, tang, drill, metal, gid) = r
        typ = CATEGORY.get(cat)
        if typ is None:
            skipped.append(name)
            continue
        e = {"id": f"mk_{gid}", "makera_id": gid, "name": name, "type": typ, "source": "Makera Studio library (local)",
             "shank_diameter": num(shank), "cutting_length": num(flute), "shoulder_length": num(shoulder),
             "metal": bool(metal), "group": group_path(grp), "number": int(number) if number is not None else None}
        if typ in ("flat", "ball"):
            e["tip_diameter"] = num(maxd) or num(tip) or num(shank)
            if typ == "ball":
                e["corner_radius"] = num(corner)
        elif typ == "vbit":
            e["tip_diameter"] = num(tip)
            e["included_angle_deg"] = 2 * num(half) if num(half) else None
        elif typ == "chamfer":
            e["tip_diameter"] = num(tip)
            e["included_angle_deg"] = num(angle)
            e["max_diameter"] = num(maxd)
        elif typ == "drill":
            e["tip_diameter"] = num(maxd) or num(tip)
        elif typ == "thread_mill":
            e["tip_diameter"] = num(maxd)
            e["thread"] = {"spec": tspec, "pitch": num(pitch), "angle_deg": num(tang), "drill_diameter": num(drill)}
        elif typ == "tapered_ball":
            e["tip_diameter"] = 2 * num(corner) if num(corner) else None
            e["max_diameter"] = num(maxd)
            e["taper_angle_deg"] = None  # not in Makera's library: OPEN, measure
        e["stickout"] = None
        e["presets"] = presets.get(cid, {})
        tools.append(e)
    out = {"_about": "Generated from the local Makera Studio library by tools/import_makera_library.py. "
                     "Git-ignored; never commit it. Measured data in data/tool_library.json overrides it.",
           "machines": machines, "materials": sorted(set(materials.values())),
           "groups": [{"path": group_path(g)} for g in groups], "tools": tools}
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as fh:
        json.dump(out, fh, indent=1, ensure_ascii=False)
    by = {}
    for t in tools:
        by[t["type"]] = by.get(t["type"], 0) + 1
    print(f"{len(tools)} bits -> {a.out}  {by}")
    if skipped:
        print("skipped (unknown category):", skipped)
    print(f"{sum(len(t['presets']) for t in tools)} material presets, {len(materials)} materials")


if __name__ == "__main__":
    main()
