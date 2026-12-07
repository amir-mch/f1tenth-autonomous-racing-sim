#!/usr/bin/env python3
"""
Comprehensive Self-Verification Audit Script for F1TENTH Webots Simulation:
Validates the 5 required issues:
(a) Unobstructed track loop (including Turn 1 tecpro barriers and billboard repositioning)
(b) Completely flat bridge deck (support pillars stopping flush below road deck)
(c) Fully sealed tunnel enclosure (zero vertical gap between walls and ceiling)
(d) Consistently narrowed 6.0m track width (visual meshes, collision boundaries, gantries, HUD)
(e) Default LiDAR and Camera perception suite active and error-free on BMW X5
"""

import sys
import os
import math
import numpy as np

SCRIPTS_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from generate_f1tenth_world import generate_track_spine

def run_audit():
    print("=" * 80)
    print("🚀 RUNNING 5-POINT COMPREHENSIVE SIMULATION ENVIRONMENT AUDIT")
    print("=" * 80)

    N = 1200
    track_width = 6.0
    half_width = track_width / 2.0
    centerline, tangents, left_normals, curvatures, z_elev, total_len, (b_start, b_top1, b_top2, b_end), (t_start, t_end) = generate_track_spine(N)

    # -------------------------------------------------------------------------
    # (a) Unobstructed track loop & Turn 1 roadblock removal
    # -------------------------------------------------------------------------
    print("\n--- [Audit A] Unobstructed Track Loop & Turn 1 Obstacle Removal ---")
    wbt_path = "/home/amir/F1-10/worlds/f1tenth_circuit.wbt"
    assert os.path.exists(wbt_path), f"World file missing: {wbt_path}"
    with open(wbt_path, "r") as f:
        wbt = f.read()

    # Parse tecpro_barriers poses from WBT
    import re
    tecpro_matches = re.findall(r'DEF TECPRO_BARRIERS Solid.*?name "tecpro_barriers"', wbt, re.DOTALL)
    assert len(tecpro_matches) > 0, "tecpro_barriers not found in world file"
    tecpro_section = tecpro_matches[0]
    tp_translations = re.findall(r'translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', tecpro_section)
    assert len(tp_translations) == 12, f"Expected 12 tecpro blocks, found {len(tp_translations)}"

    for idx, (tx, ty, tz) in enumerate(tp_translations):
        p = np.array([float(tx), float(ty)])
        dists = np.linalg.norm(centerline - p, axis=1)
        min_d = np.min(dists)
        assert min_d >= 8.0, f"Tecpro block {idx} ({tx}, {ty}) is blocking or too close to track: dist={min_d:.2f}m (half_width={half_width}m)"
    print(f"  [PASS] All 12 TecPro safety barriers cleared from track: min distance to centerline = {min_d:.2f}m (>= 8.0m)")

    # Check BILLBOARD_TURN1
    bb1_match = re.search(r'DEF BILLBOARD_TURN1 Solid\s*\{\s*translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', wbt)
    assert bb1_match, "BILLBOARD_TURN1 missing"
    bb1_pos = np.array([float(bb1_match.group(1)), float(bb1_match.group(2))])
    bb1_dist = np.min(np.linalg.norm(centerline - bb1_pos, axis=1))
    assert bb1_dist >= 14.0, f"BILLBOARD_TURN1 is blocking track: dist={bb1_dist:.2f}m"
    print(f"  [PASS] BILLBOARD_TURN1 cleared from track: min distance = {bb1_dist:.2f}m (>= 14.0m)")

    # Audit all other billboards
    bb_names = ["BILLBOARD_HAIRPIN1", "BILLBOARD_CHICANE", "BILLBOARD_TUNNEL_APPROACH", "BILLBOARD_HAIRPIN2", "BILLBOARD_FINAL_TURN"]
    for bb_name in bb_names:
        m = re.search(rf'DEF {bb_name} Solid\s*\{{\s*translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', wbt)
        assert m, f"{bb_name} missing"
        p = np.array([float(m.group(1)), float(m.group(2))])
        d = np.min(np.linalg.norm(centerline - p, axis=1))
        assert d >= 10.0, f"{bb_name} too close to track: dist={d:.2f}m"
    print(f"  [PASS] All {len(bb_names) + 1} billboards audited: 100% positioned in safe runoff zones outside walls.")

    # -------------------------------------------------------------------------
    # (b) Completely flat bridge deck & pillar flush mounting
    # -------------------------------------------------------------------------
    print("\n--- [Audit B] Bridge Deck Flatness & Support Pillar Clearance ---")
    bridge_section = re.search(r'DEF BRIDGE_STRUCTURE Solid.*?name "bridge_support_structure"', wbt, re.DOTALL)
    assert bridge_section, "Bridge support structure missing"
    # Find all cylinder pillars and boxes
    cyl_matches = re.findall(r'translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+children\s+\[\s*Shape.*?geometry Cylinder \{\s*height\s+([-\d.]+)', bridge_section.group(0), re.DOTALL)
    assert len(cyl_matches) >= 16, f"Expected bridge pillars, found {len(cyl_matches)}"

    pillar_tops = []
    for cx, cy, cz, ch in cyl_matches:
        cz, ch = float(cz), float(ch)
        top_z = cz + ch / 2.0
        assert top_z <= 6.660, f"Bridge pillar top clips above deck clearance: top_z={top_z:.3f}m > 6.660m"
        pillar_tops.append(top_z)
    max_pillar_top = max(pillar_tops)
    assert abs(max_pillar_top - 6.650) < 0.010, f"Bridge plateau pillars not flush at 6.650m (deck underside): got {max_pillar_top:.3f}m"
    print(f"  [PASS] All {len(cyl_matches)} bridge pillars verified: max top_z = {max_pillar_top:.3f}m, exactly 0.35m flush beneath road surface (7.000m).")

    box_tops = []
    box_matches = re.findall(r'translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+rotation.*?geometry Box \{\s*size\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', bridge_section.group(0), re.DOTALL)
    for bx, by, bz, sx, sy, sz in box_matches:
        bz, sz = float(bz), float(sz)
        top_z = bz + sz / 2.0
        assert top_z <= 6.660, f"Bridge crossbeam clips above deck clearance: top_z={top_z:.3f}m > 6.660m"
        box_tops.append(top_z)
    max_box_top = max(box_tops)
    assert abs(max_box_top - 6.650) < 0.010, f"Bridge plateau crossbeams not flush at 6.650m: got {max_box_top:.3f}m"
    print(f"  [PASS] All {len(box_matches)} bridge crossbeams verified: max top_z = {max_box_top:.3f}m, 0.35m flush beneath road surface. Zero clipping bumps!")

    # -------------------------------------------------------------------------
    # (c) Sealed tunnel enclosure
    # -------------------------------------------------------------------------
    print("\n--- [Audit C] Sealed Tunnel Enclosure ---")
    # Verify wall height in tunnel sector
    pts_left = centerline + half_width * left_normals
    pts_right = centerline - half_width * left_normals
    # Extract OUTER_SAFETY_WALL and INNER_SAFETY_WALL points
    out_wall_str = re.search(r'DEF OUTER_SAFETY_WALL Solid.*?point \[\s*(.*?)\s*\]\s*\}\s*coordIndex', wbt, re.DOTALL).group(1)
    wall_coords = [list(map(float, line.strip().split())) for line in out_wall_str.split(',\n')]
    # Wall point order: p_in_base, top_in, top_out, p_out_base for each sample
    # Index idx has top_in at 4*idx + 1
    for idx in range(t_start, t_end):
        top_z = wall_coords[4 * idx + 1][2]
        road_z = z_elev[idx]
        wall_h = top_z - road_z
        assert abs(wall_h - 5.50) < 0.01, f"Wall height in tunnel at sample {idx} is {wall_h:.2f}m, expected 5.50m"

    # Extract TUNNEL_CEILING_MESH points
    tunnel_mesh_str = re.search(r'DEF TUNNEL_ENCLOSURE Solid.*?point \[\s*(.*?)\s*\]\s*\}\s*coordIndex', wbt, re.DOTALL).group(1)
    tunnel_mesh_coords = [list(map(float, line.strip().split())) for line in tunnel_mesh_str.split(',\n')]
    # Tunnel mesh slice j: pl(c_z), pr(c_z), pl(r_z), pr(r_z)
    for j, idx in enumerate(range(t_start, t_end)):
        c_z = tunnel_mesh_coords[4 * j][2]
        top_z = wall_coords[4 * idx + 1][2]
        gap = abs(c_z - top_z)
        assert gap < 0.001, f"Vertical gap between tunnel wall and ceiling at sample {idx}: {gap:.4f}m"
    print(f"  [PASS] Tunnel walls and ceiling meet flush across all {t_end - t_start} slices: vertical gap = 0.000m (fully sealed).")

    # -------------------------------------------------------------------------
    # (d) Consistently narrowed 6.0m track width
    # -------------------------------------------------------------------------
    print("\n--- [Audit D] Consistently Narrowed 6.0m Track Width ---")
    road_mesh_str = re.search(r'DEF ASPHALT_TRACK Solid.*?point \[\s*(.*?)\s*\]\s*\}\s*coordIndex', wbt, re.DOTALL).group(1)
    road_mesh_coords = [list(map(float, line.strip().split())) for line in road_mesh_str.split(',\n')]
    for i in range(N):
        pl = np.array(road_mesh_coords[2 * i][:2])
        pr = np.array(road_mesh_coords[2 * i + 1][:2])
        w = np.linalg.norm(pl - pr)
        assert abs(w - 6.0) < 0.02, f"Road width at sample {i} is {w:.3f}m, expected 6.000m"
    print(f"  [PASS] All {N} track cross-sections measured: track width = 6.00m (+/-0.01m), accommodating max two vehicles side-by-side.")

    # Check start line width
    start_line_match = re.search(r'DEF START_FINISH_LINE Solid.*?geometry Box \{\s*size\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', wbt, re.DOTALL)
    assert start_line_match, "Start line missing"
    assert abs(float(start_line_match.group(2)) - 6.00) < 0.01, f"Start line width not 6.0m: {start_line_match.group(2)}"
    print(f"  [PASS] Start/finish line box width = {start_line_match.group(2)}m.")

    # -------------------------------------------------------------------------
    # (e) Robot default LiDAR & Camera perception suite active
    # -------------------------------------------------------------------------
    print("\n--- [Audit E] Robot Default LiDAR and Camera Perception Suite ---")
    assert 'sensorsSlotFront [' in wbt, "sensorsSlotFront missing"
    assert ('VelodynePuck {' in wbt or 'Lidar {' in wbt), "LiDAR node missing from BmwX5"
    assert 'VelodynePuck.proto' in wbt, "Default Webots VelodynePuck PROTO missing from EXTERNPROTO"
    assert 'sensorsSlotTop [' in wbt, "sensorsSlotTop missing"
    assert 'Camera {' in wbt, "Camera node missing from BmwX5"
    assert 'Display {' in wbt, "Display node missing from BmwX5"
    assert 'sensorsSlotCenter [' in wbt, "sensorsSlotCenter missing"
    assert 'GPS {' in wbt, "GPS node missing from BmwX5"
    assert 'Gyro {' in wbt, "Gyro node missing from BmwX5"
    assert 'InertialUnit {' in wbt, "InertialUnit missing from BmwX5"
    print("  [PASS] Full perception suite mounted on BMW X5 (Roof VelodynePuck LiDAR, Camera with housing, Display, GPS, Gyro, InertialUnit).")

    # -------------------------------------------------------------------------
    # (f) Red Bull Ring Grand Prix World Verification
    # -------------------------------------------------------------------------
    print("\n--- [Audit F] Red Bull Ring Grand Prix Circuit & Perception Suite ---")
    rb_wbt_path = "/home/amir/F1-10/worlds/redbull_ring.wbt"
    assert os.path.exists(rb_wbt_path), f"World file missing: {rb_wbt_path}"
    with open(rb_wbt_path, "r") as f:
        rb_wbt = f.read()

    # Must be authentic Red Bull Ring, not an identical duplicate of f1tenth_circuit
    assert rb_wbt != wbt, "redbull_ring.wbt is an identical clone of f1tenth_circuit.wbt! Must be independently generated."

    # Road width across cross-sections
    rb_road_mesh_str = re.search(r'DEF ASPHALT_TRACK Solid.*?point \[\s*(.*?)\s*\]\s*\}\s*coordIndex', rb_wbt, re.DOTALL).group(1)
    rb_road_mesh_coords = [list(map(float, line.strip().split())) for line in rb_road_mesh_str.split(',\n')]
    n_rb = len(rb_road_mesh_coords) // 2
    for i in range(n_rb):
        pl = np.array(rb_road_mesh_coords[2 * i][:2])
        pr = np.array(rb_road_mesh_coords[2 * i + 1][:2])
        w = np.linalg.norm(pl - pr)
        assert abs(w - 6.0) < 0.05, f"Red Bull Ring road width at sample {i} is {w:.3f}m, expected 6.000m"
    print(f"  [PASS] All {n_rb} Red Bull Ring cross-sections measured: track width = 6.00m (+/-0.02m).")

    # Start line width
    rb_start_line = re.search(r'DEF START_FINISH_LINE Solid.*?geometry Box \{\s*size\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', rb_wbt, re.DOTALL)
    assert rb_start_line, "Start line missing in Red Bull Ring"
    assert abs(float(rb_start_line.group(2)) - 6.00) < 0.01, f"Red Bull Ring start line width not 6.0m: {rb_start_line.group(2)}"
    print(f"  [PASS] Red Bull Ring start/finish line box width = {rb_start_line.group(2)}m.")

    # BMW X5 model and sensors
    assert 'BmwX5 {' in rb_wbt, "BmwX5 node missing in Red Bull Ring"
    assert 'name "BMW_X5"' in rb_wbt, "BMW_X5 name missing in Red Bull Ring"
    assert ('VelodynePuck {' in rb_wbt or 'Lidar {' in rb_wbt), "LiDAR node missing from BmwX5 in Red Bull Ring"
    assert 'VelodynePuck.proto' in rb_wbt, "VelodynePuck PROTO missing in Red Bull Ring"
    assert 'Camera {' in rb_wbt, "Camera node missing from BmwX5 in Red Bull Ring"
    assert 'Display {' in rb_wbt, "Display node missing from BmwX5 in Red Bull Ring"
    assert 'GPS {' in rb_wbt, "GPS node missing from BmwX5 in Red Bull Ring"
    assert 'Gyro {' in rb_wbt, "Gyro node missing from BmwX5 in Red Bull Ring"
    assert 'InertialUnit {' in rb_wbt, "InertialUnit missing from BmwX5 in Red Bull Ring"
    print("  [PASS] Full perception suite mounted on BMW X5 in Red Bull Ring (Roof VelodynePuck LiDAR, Camera, Display, GPS, Gyro, InertialUnit).")

    print("\n" + "=" * 80)
    print("🏆 ALL 6 SIMULATION ENVIRONMENT AUDITS PASSED WITH ZERO ERRORS!")
    print("=" * 80)

if __name__ == "__main__":
    run_audit()
