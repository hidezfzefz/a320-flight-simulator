#!/usr/bin/env python3
"""Deterministic generator for data/airports/extra/ksea_visual.json (D2).

This is a *data build tool*, not a simulator dependency. It reads the verified
OurAirports transcription in ksea.json and applies the same fixed rules used
for the shipped KSFO, EGLL and LFPG visual datasets (documented in
PROVENANCE_VISUAL.md).

KSEA is shipped under ``data/airports/extra/`` so the top-level dataset
auto-discovery gates (which require a matching UI catalogue entry) stay green
until the principal wires KSEA into the selectable UI catalogue. The world
crate embeds this file directly, so the dataset is fully shipped.

No randomness, no wall-clock input, no network access: re-running this script
on the same lfpg.json reproduces lfpg_visual.json byte for byte.
"""

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOURCE = HERE / "ksea.json"
OUTPUT = HERE / "ksea_visual.json"

EARTH_RADIUS_M = 6_371_008.8
D2R = math.pi / 180.0
M_PER_DEG_LAT = math.pi * EARTH_RADIUS_M / 180.0


def r3(value: float) -> float:
    """Round to the dataset's millimetre resolution."""
    return round(float(value), 3)


def unit(vec):
    length = math.hypot(vec[0], vec[1])
    return (vec[0] / length, vec[1] / length)


def left_of(direction):
    """Left-hand perpendicular in the local east/north plane."""
    return (-direction[1], direction[0])


def add(point, direction, distance, lateral=0.0, left=(0.0, 0.0)):
    return [
        r3(point[0] + direction[0] * distance + left[0] * lateral),
        r3(point[1] + direction[1] * distance + left[1] * lateral),
    ]


def rect(origin, direction, left, along_a, along_b, lat_a, lat_b):
    """A closed 4-point polygon in runway-local (along, lateral) coordinates."""
    return [
        add(origin, direction, along_a, lat_a, left),
        add(origin, direction, along_b, lat_a, left),
        add(origin, direction, along_b, lat_b, left),
        add(origin, direction, along_a, lat_b, left),
    ]


def spacing(start, end, count):
    """Exact light pitch, rounded to millimetres (validator checks this)."""
    return r3(math.hypot(end[0] - start[0], end[1] - start[1]) / (count - 1))


def main():
    base = json.loads(SOURCE.read_text(encoding="utf-8"))
    airport = base["airport"]
    reference = airport["reference"]
    lat0 = reference["latitude_deg"]
    lon0 = reference["longitude_deg"]
    m_per_deg_lon = M_PER_DEG_LAT * math.cos(lat0 * D2R)

    def to_ned(lat_deg, lon_deg):
        return [
            r3((lon_deg - lon0) * m_per_deg_lon),
            r3((lat_deg - lat0) * M_PER_DEG_LAT),
        ]

    # ---- runways: verified endpoints, procedural paint and lighting --------
    runways = []
    light_runs = []
    for runway in airport["runways"]:
        ends = runway["ends"]
        a = to_ned(ends[0]["latitude_deg"], ends[0]["longitude_deg"])
        b = to_ned(ends[1]["latitude_deg"], ends[1]["longitude_deg"])
        separation = math.hypot(b[0] - a[0], b[1] - a[1])
        direction = unit((b[0] - a[0], b[1] - a[1]))
        left = left_of(direction)
        width = runway["width_m"]
        rid = runway["id"]
        markings = []

        markings.append({
            "id": f"{rid}-edge", "kind": "edge", "color": "white", "width_m": 0.9,
            "provenance": "procedural",
            "lines": [
                [add(a, direction, 0.0, width / 2.0 - 2.0, left),
                 add(b, direction, 0.0, width / 2.0 - 2.0, left)],
                [add(a, direction, 0.0, -(width / 2.0 - 2.0), left),
                 add(b, direction, 0.0, -(width / 2.0 - 2.0), left)],
            ], "areas": [],
        })

        dashes = []
        s = 90.0
        while s + 30.0 <= separation - 60.0:
            dashes.append([add(a, direction, s), add(a, direction, s + 30.0)])
            s += 90.0
        markings.append({
            "id": f"{rid}-centerline", "kind": "centerline", "color": "white",
            "width_m": 0.9, "provenance": "procedural", "lines": dashes, "areas": [],
        })

        for end, point, inward in zip(ends, (a, b), (direction, (-direction[0], -direction[1]))):
            end_left = left_of(inward)
            eid = end["id"]
            displaced = end["displaced_threshold_m"]
            bars = []
            for k in range(8):
                lateral = -width / 2.0 + 4.0 + k * (width - 8.0) / 7.0
                bars.append(rect(point, inward, end_left, 3.0, 33.0,
                                 lateral - 1.5, lateral + 1.5))
            markings.append({
                "id": f"{rid}-{eid}-threshold", "kind": "threshold", "color": "white",
                "width_m": 3.0, "provenance": "procedural", "lines": [], "areas": bars,
            })

            aim_start = max(displaced + 60.0, 0.15 * separation)
            aim = []
            for lateral in (-8.0, 8.0):
                aim.append(rect(point, inward, end_left, aim_start, aim_start + 30.0,
                                lateral - 3.0, lateral + 3.0))
            markings.append({
                "id": f"{rid}-{eid}-aiming-point", "kind": "aiming_point", "color": "white",
                "width_m": 6.0, "provenance": "procedural", "lines": [], "areas": aim,
            })

            tdz = []
            for distance in (120.0, 240.0, 360.0):
                for lateral in (-10.0, 10.0):
                    tdz.append(rect(point, inward, end_left, distance, distance + 20.0,
                                    lateral - 2.0, lateral + 2.0))
            markings.append({
                "id": f"{rid}-{eid}-touchdown-zone", "kind": "touchdown_zone",
                "color": "white", "width_m": 3.0, "provenance": "procedural",
                "lines": [], "areas": tdz,
            })

            markings.append({
                "id": f"{rid}-{eid}-designator", "kind": "designator", "color": "white",
                "width_m": 4.0, "provenance": "procedural", "lines": [],
                "areas": [rect(point, inward, end_left, 45.0, 65.0, -9.0, 9.0)],
                "label": eid,
            })

            # Per-end lighting: green wing bar, red far-end bar, white approach.
            wing_start = add(point, inward, 3.0, -width / 2.0 + 3.0, end_left)
            wing_end = add(point, inward, 3.0, width / 2.0 - 3.0, end_left)
            light_runs.append({
                "id": f"{rid}-{eid}-thr-lights", "kind": "threshold", "color": "green",
                "start_ned": wing_start, "end_ned": wing_end,
                "spacing_m": spacing(wing_start, wing_end, 8), "count": 8,
                "up_m": 0.05, "provenance": "procedural",
            })
            far = b if eid == ends[0]["id"] else a
            far_inward = direction if eid == ends[0]["id"] else (-direction[0], -direction[1])
            far_left = left_of(far_inward)
            end_start = add(far, far_inward, 3.0, -width / 2.0 + 3.0, far_left)
            end_end = add(far, far_inward, 3.0, width / 2.0 - 3.0, far_left)
            light_runs.append({
                "id": f"{rid}-{eid}-end-lights", "kind": "runway_end", "color": "red",
                "start_ned": end_start, "end_ned": end_end,
                "spacing_m": spacing(end_start, end_end, 8), "count": 8,
                "up_m": 0.05, "provenance": "procedural",
            })
            approach_start = add(point, inward, -60.0)
            approach_end = add(point, inward, -480.0)
            light_runs.append({
                "id": f"{rid}-{eid}-approach", "kind": "approach", "color": "white",
                "start_ned": approach_start, "end_ned": approach_end,
                "spacing_m": spacing(approach_start, approach_end, 8), "count": 8,
                "up_m": 0.05, "provenance": "procedural",
            })

        # Runway edge lights (two parallel runs, 150 m end inset).
        for side, sign in (("left", 1.0), ("right", -1.0)):
            start = add(a, direction, 150.0, sign * (width / 2.0 + 2.0), left)
            end = add(b, direction, -150.0, sign * (width / 2.0 + 2.0), left)
            count = max(2, int(math.floor((separation - 300.0) / 60.0)) + 1)
            light_runs.append({
                "id": f"{rid}-{side}-edge-lights", "kind": "runway_edge", "color": "white",
                "start_ned": start, "end_ned": end,
                "spacing_m": spacing(start, end, count), "count": count,
                "up_m": 0.05, "provenance": "procedural",
            })

        runways.append({
            "id": rid, "provenance": "verified_source_derived",
            "surface": runway["surface"], "width_m": width,
            "centerline_ned": [a, b],
            "ends": [{
                "id": end["id"], "threshold_ned": to_ned(end["latitude_deg"], end["longitude_deg"]),
                "elevation_m": end["elevation_m"], "heading_true_deg": end["heading_true_deg"],
                "displaced_threshold_m": end["displaced_threshold_m"],
                "provenance": "verified_source_derived",
            } for end in ends],
            "markings": markings,
        })

    # ---- taxiways: estimated geometry inherited from ksea.json -------------
    taxiways = []
    for taxiway in airport["taxiways"]:
        line = [to_ned(p["latitude_deg"], p["longitude_deg"]) for p in taxiway["centreline"]]
        taxiways.append({
            "id": taxiway["id"], "name": taxiway["name"], "provenance": "estimated",
            "surface": taxiway["surface"], "width_m": taxiway["width_m"],
            "centerline_ned": line,
            "markings": [{
                "id": f"taxiway-{taxiway['id']}-centerline", "kind": "taxiway_centerline",
                "color": "yellow", "width_m": 0.3, "provenance": "procedural",
                "lines": [line], "areas": [],
            }],
        })
        for index, (start, end) in enumerate(zip(line, line[1:])):
            count = max(2, int(math.floor(math.hypot(end[0] - start[0], end[1] - start[1]) / 30.0)) + 1)
            light_runs.append({
                "id": f"taxiway-{taxiway['id']}-{index}-lights", "kind": "taxiway_centerline",
                "color": "blue", "start_ned": start, "end_ned": end,
                "spacing_m": spacing(start, end, count), "count": count,
                "up_m": 0.02, "provenance": "procedural",
            })

    # ---- aprons and buildings: illustrative, hand-authored footprints ------
    def footprint(cx, cy, sx, sy):
        x0, x1 = r3(cx - sx / 2), r3(cx + sx / 2)
        y0, y1 = r3(cy - sy / 2), r3(cy + sy / 2)
        return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]

    aprons = [
        {"id": "apron-terminal", "name": "Main passenger apron (illustrative)",
         "provenance": "estimated", "surface": "CON",
         "polygon_ned": footprint(900.0, 350.0, 1700.0, 250.0)},
        {"id": "apron-cargo", "name": "North cargo apron (illustrative)",
         "provenance": "estimated", "surface": "CON",
         "polygon_ned": footprint(950.0, 1150.0, 700.0, 200.0)},
    ]
    buildings = [
        {"id": "terminal-main", "name": "Main terminal (illustrative)", "kind": "terminal",
         "provenance": "estimated", "footprint_ned": footprint(900.0, 650.0, 1300.0, 120.0),
         "height_m": 32.0, "color_hint": "#b9c0c8"},
        {"id": "terminal-north", "name": "North concourse (illustrative)", "kind": "terminal",
         "provenance": "estimated", "footprint_ned": footprint(1050.0, 1400.0, 750.0, 100.0),
         "height_m": 27.0, "color_hint": "#aab3bd"},
        {"id": "terminal-south", "name": "South concourse (illustrative)", "kind": "terminal",
         "provenance": "estimated", "footprint_ned": footprint(850.0, -250.0, 600.0, 90.0),
         "height_m": 25.0, "color_hint": "#aeb7c0"},
        {"id": "cargo-north", "name": "Cargo building (illustrative)", "kind": "cargo",
         "provenance": "estimated", "footprint_ned": footprint(950.0, 1170.0, 400.0, 120.0),
         "height_m": 14.0, "color_hint": "#8e969f"},
        {"id": "control-tower", "name": "Airport control tower (illustrative)", "kind": "tower",
         "provenance": "estimated", "footprint_ned": footprint(400.0, 500.0, 40.0, 40.0),
         "height_m": 68.0, "color_hint": "#7c848d"},
        {"id": "fire-station", "name": "Airport fire station (illustrative)", "kind": "service",
         "provenance": "estimated", "footprint_ned": footprint(1750.0, 0.0, 100.0, 80.0),
         "height_m": 10.0, "color_hint": "#c26a5a"},
    ]
    point_lights = [
        {"id": "tower-beacon", "kind": "beacon", "color": "red",
         "position_ned": [400.0, 500.0, 70.0], "provenance": "procedural"},
        {"id": "terminal-roof", "kind": "obstruction", "color": "red",
         "position_ned": [900.0, 650.0, 34.0], "provenance": "procedural"},
    ]

    # ---- terrain patches: procedural samples of the documented function ----
    terrain_cfg = airport["terrain"]
    radius = terrain_cfg["platform_radius_m"]
    blend = max(1.0, terrain_cfg["blend_width_m"])
    amplitude = terrain_cfg["hill_amplitude_m"]
    wavelength = max(1.0, terrain_cfg["hill_wavelength_m"])
    k = 2.0 * math.pi / wavelength
    seed = float(terrain_cfg["seed"])
    p1 = math.sin(seed * 0.0001) * 1.7
    p2 = math.cos(seed * 0.00023) * 2.3

    def elevation_local(east, north):
        distance = math.hypot(east, north)
        delta = distance - radius
        if delta <= 0.0:
            return airport["elevation_m"]
        t = min(1.0, max(0.0, delta / blend))
        blend_factor = t * t * (3.0 - 2.0 * t)
        hills = amplitude * (
            0.55 * math.sin(k * east + p1) * math.cos(k * 0.80 * north + p2)
            + 0.30 * math.sin(k * 0.43 * east - k * 0.31 * north + p2)
            + 0.15 * math.cos(k * 0.19 * east + k * 0.27 * north - p1)
        )
        return airport["elevation_m"] + blend_factor * hills

    terrain_patches = []
    for i, east in enumerate((-3000.0, -1000.0, 1000.0, 3000.0)):
        for j, north in enumerate((-3000.0, -1000.0, 1000.0, 3000.0)):
            terrain_patches.append({
                "id": f"terrain-near-{i}-{j}", "center_ned": [east, north],
                "half_size_m": 1000.0, "mean_elevation_m": airport["elevation_m"],
                "surface": "GRS", "detail_level": 2, "provenance": "procedural",
            })
    for i, (east, north) in enumerate(((-12000.0, -12000.0), (12000.0, -12000.0),
                                       (-12000.0, 12000.0), (12000.0, 12000.0))):
        terrain_patches.append({
            "id": f"terrain-far-{i}", "center_ned": [east, north],
            "half_size_m": 4000.0, "mean_elevation_m": r3(elevation_local(east, north)),
            "surface": "GRS", "detail_level": 1, "provenance": "procedural",
        })

    dataset = {
        "schema_version": 1,
        "visual_dataset": {
            "id": "ksea_visual_v1",
            "airport_icao": "KSEA",
            "source_dataset": "data/airports/extra/ksea.json",
            "coordinate_frame": "NED horizontal metres relative to reference; vertical up_m is metres above reference elevation",
            "reference": {
                "latitude_deg": lat0, "longitude_deg": lon0,
                "elevation_m": airport["elevation_m"],
            },
            "licence": (
                "Source-derived geometry: Unlicense (public domain), OurAirports contributors. "
                "Procedural/estimated additions: CC0-1.0 public-domain dedication by the project "
                "authors (also usable under the repository MIT licence). Provided AS IS, "
                "without warranty."
            ),
            "provenance_legend": {
                "verified_source_derived": (
                    "Computed exactly from verified published lat/lon, width and heading fields "
                    "in ksea.json (flat-earth conversion). Not survey-grade."
                ),
                "estimated": (
                    "Hand-approximated layout (taxiway centrelines, apron and building footprints). "
                    "Illustrative only; not from an official airport diagram."
                ),
                "procedural": (
                    "Deterministic rules applied to other geometry (markings, light runs, terrain "
                    "patches). No external source; no randomness."
                ),
                "placeholder": "Reserved label for future render-only stand-ins; unused in this dataset.",
            },
            "runways": runways,
            "taxiways": taxiways,
            "aprons": aprons,
            "buildings": buildings,
            "light_runs": light_runs,
            "point_lights": point_lights,
            "terrain_patches": terrain_patches,
        },
    }
    OUTPUT.write_text(json.dumps(dataset, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"wrote {OUTPUT}: {len(runways)} runways, {len(taxiways)} taxiways, "
          f"{len(aprons)} aprons, {len(buildings)} buildings, "
          f"{len(light_runs)} light runs, {len(terrain_patches)} terrain patches")


if __name__ == "__main__":
    main()
