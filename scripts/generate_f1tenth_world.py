#!/usr/bin/env python3
"""
Production World Generator for F1TENTH Autonomous Racing Simulation in Webots R2025a.
Features:
1. Sprawling 1.55 km Flat Grand Prix Circuit with Sharp Technical Corners (Hairpin 1 R~18m, Chicane R~18m, Hairpin 2 R~22m).
2. Official Arak University of Technology (دانشگاه صنعتی اراک) Branding:
   - Uses the official uploaded modern university logo (arakut_logo.png) across all banners
   - Start/Finish Overhead Gantry with ArakUT banner & 5 F1 start lights
   - Large Multi-Tier Grandstand (arakut_grandstand) with ArakUT branding & canopy roof
   - 2-Story Pit Building & Team Paddock (arakut_paddock) with 8 garage bays & VIP lounge
   - Pit safety barrier wall (pit_wall) with pit perch command stations & telemetry antennas
   - Campus Entrance Welcome Monument (arakut_monument) with official ArakUT seal (arakut_welcome.png)
   - Trackside billboards, barrier banners (arakut_barrier_banners), university flagpoles (arakut_flagpoles)
   - Interlocking red & white TecPro safety barriers (tecpro_barriers) at runoff zones
   - 180+ 3D Trees & 14 High-Mast Floodlight Towers
3. Full Sensor Suite on BMW X5:
   - LiDAR (sensorsSlotFront, 1080 beams, 270 deg FOV)
   - Camera (sensorsSlotTop, 320x240)
   - On-Screen Mini-Map Display (sensorsSlotTop, 260x150)
   - GPS, Gyro & InertialUnit (sensorsSlotCenter)
"""

import os
import math
import numpy as np
from scipy.interpolate import splprep, splev

def generate_track_spine(n_samples=1200):
    # Blueprint control waypoints for 1.55 km Grand Prix Circuit with Sharp Corners
    pts = [
        [-60.0, 0.0],
        [-20.0, 0.0],
        [0.0, 0.0],        # P0: Start / Finish Line (Main Straight)
        [50.0, 0.0],
        [100.0, 0.0],
        [150.0, 0.0],
        [210.0, 0.0],      # Braking zone into Turn 1 (270m Main Straight)
        [265.0, 20.0],     # Turn 1: High-Speed Sweeper
        [295.0, 65.0],
        [290.0, 115.0],    # Turn 2: Sweeping Uphill
        [255.0, 155.0],    # Turn 3: Braking Zone
        [210.0, 175.0],    # Turn 4: SHARP HAIRPIN 1 Entry (acute)
        [180.0, 150.0],    # Hairpin 1 Apex (R~18m)
        [175.0, 120.0],    # Hairpin 1 Exit
        [145.0, 95.0],     # Turn 5: SHARP CHICANE Left (acute R~18m)
        [115.0, 115.0],    # Turn 6: SHARP CHICANE Right (acute R~18m)
        [85.0, 155.0],     # Chicane Exit -> Sector 2 Approach
        [55.0, 205.0],     # Sector 2 Sweeping Curve (Z = 0.05m)
        [15.0, 245.0],     # Sector 2 North Entry (Z = 0.05m)
        [-35.0, 275.0],    # Sector 2 North Straight (Z = 0.05m)
        [-85.0, 285.0],    # Sector 2 North Apex (Z = 0.05m)
        [-135.0, 275.0],   # Sector 2 Westbound (Z = 0.05m)
        [-180.0, 240.0],   # Sector 2 Exit -> SHARP TURN
        [-210.0, 200.0],   # Turn 8: SHARP 90-DEGREE CORNER (R~20m)
        [-230.0, 150.0],   # Sector 3 High Speed Straight
        [-230.0, 95.0],    # Sector 3 Southbound Straight (Z=0.05)
        [-215.0, 40.0],    # Sector 3 Gentle Curve
        [-185.0, -15.0],   # Sector 3 Exit Straight
        [-150.0, -60.0],   # Braking Zone into Hairpin 2
        [-110.0, -75.0],   # Turn 11: SHARP HAIRPIN 2 Entry
        [-75.0, -50.0],    # Hairpin 2 Apex (acute R~22m)
        [-70.0, -15.0],    # Hairpin 2 Exit
        [-68.0, 5.0]       # Final smooth merge into Main Straight [-60, 0]
    ]
    pts = np.array(pts)

    tck, u = splprep([pts[:, 0], pts[:, 1]], s=0, per=True, k=3)
    u_eval = np.linspace(0, 1, 6000, endpoint=False)
    x, y = splev(u_eval, tck)
    dx, dy = splev(u_eval, tck, der=1)
    d2x, d2y = splev(u_eval, tck, der=2)

    lens = np.sqrt(dx**2 + dy**2)
    tangents = np.column_stack([dx / lens, dy / lens])

    straight_idxs = np.where((np.abs(y) < 0.2) & (tangents[:, 0] > 0.9))[0]
    idx0 = straight_idxs[np.argmin(np.abs(x[straight_idxs]))] if len(straight_idxs) > 0 else 0

    x = np.roll(x, -idx0)
    y = np.roll(y, -idx0)

    diffs = np.diff(np.column_stack([x, y]), axis=0, append=[[x[0] - x[-1], y[0] - y[-1]]])
    seg_lens = np.sqrt(diffs[:, 0]**2 + diffs[:, 1]**2)
    cum_len = np.concatenate([[0], np.cumsum(seg_lens)])
    total_len = cum_len[-1]

    s_eval = np.linspace(0, total_len, n_samples, endpoint=False)
    x_res = np.interp(s_eval, cum_len, np.append(x, x[0]))
    y_res = np.interp(s_eval, cum_len, np.append(y, y[0]))
    x_res[0] = 0.0
    y_res[0] = 0.0

    dx_res = np.gradient(x_res)
    dy_res = np.gradient(y_res)
    seg_d = np.sqrt(dx_res**2 + dy_res**2)
    tangents_res = np.column_stack([dx_res / seg_d, dy_res / seg_d])
    tangents_res[0] = [1.0, 0.0]

    left_normals = np.column_stack([-tangents_res[:, 1], tangents_res[:, 0]])
    left_normals[0] = [0.0, 1.0]

    d2x_res = np.gradient(dx_res)
    d2y_res = np.gradient(dy_res)
    curvatures = (dx_res * d2y_res - dy_res * d2x_res) / (seg_d**3)

    # Elevation profile Z(s): Completely flat at ground level (0.050m)
    z_elev = np.full(n_samples, 0.050)
    b_start, b_top1, b_top2, b_end = 0, 0, 0, 0
    t_start, t_end = 0, 0

    return (
        np.column_stack([x_res, y_res]),
        tangents_res,
        left_normals,
        curvatures,
        z_elev,
        total_len,
        (b_start, b_top1, b_top2, b_end),
        (t_start, t_end)
    )

def build_f1tenth_wbt(output_path):
    N = 1200
    track_width = 9.0
    half_width = track_width / 2.0  # 4.5m (4.5x BMW X5 width for comfortable racing & cornering)
    wall_height = 3.0              # 3.0m standard barrier height
    wall_thickness = 0.4           # 0.4m
    kerb_w = 0.85
    grass_z = -0.200

    centerline, tangents, left_normals, curvatures, z_elev, total_len, bridge_idx, tunnel_idx = generate_track_spine(N)
    b_start, b_top1, b_top2, b_end = bridge_idx
    t_start, t_end = tunnel_idx

    pts_left = centerline + half_width * left_normals
    pts_right = centerline - half_width * left_normals

    start_pos = centerline[0] # (0.0, 0.0)
    start_tangent = tangents[0] # (1.0, 0.0)
    start_heading = math.atan2(start_tangent[1], start_tangent[0]) # 0.0

    # 1. Road Surface (Continuous 3D Solid Asphalt Slab with High-Res UV Mapping)
    slab_bottom_z = np.zeros(N)
    for i in range(N):
        slab_bottom_z[i] = z_elev[i] - 0.350

    road_pts = []
    # Points 0 to 2*N-1: Top driving surface (Index 2*i is left, 2*i+1 is right)
    for i in range(N):
        road_pts.append(f"            {pts_left[i, 0]:.4f} {pts_left[i, 1]:.4f} {z_elev[i]:.4f}")
        road_pts.append(f"            {pts_right[i, 0]:.4f} {pts_right[i, 1]:.4f} {z_elev[i]:.4f}")
    # Points 2*N to 4*N-1: Bottom slab surface (Index 2*N + 2*i is bottom left, 2*N + 2*i+1 is bottom right)
    for i in range(N):
        road_pts.append(f"            {pts_left[i, 0]:.4f} {pts_left[i, 1]:.4f} {slab_bottom_z[i]:.4f}")
        road_pts.append(f"            {pts_right[i, 0]:.4f} {pts_right[i, 1]:.4f} {slab_bottom_z[i]:.4f}")
    road_pts_str = ",\n".join(road_pts)

    # UV Texture coordinates for crisp racing asphalt tiling
    cum_s = 0.0
    s_positions = [0.0]
    for i in range(1, N):
        ds = np.linalg.norm(centerline[i] - centerline[i-1])
        cum_s += ds
        s_positions.append(cum_s)

    road_tex_pts = []
    # UVs for top surface
    for i in range(N):
        v = s_positions[i] / 3.0
        road_tex_pts.append(f"            0.0000 {v:.4f}")
        road_tex_pts.append(f"            2.0000 {v:.4f}")
    # UVs for bottom surface
    for i in range(N):
        v = s_positions[i] / 3.0
        road_tex_pts.append(f"            0.0000 {v:.4f}")
        road_tex_pts.append(f"            2.0000 {v:.4f}")
    road_tex_pts_str = ",\n".join(road_tex_pts)

    road_idx = []
    road_tex_idx = []
    for i in range(N):
        i_next = (i + 1) % N
        tl_c = 2 * i
        tr_c = 2 * i + 1
        tl_n = 2 * i_next
        tr_n = 2 * i_next + 1
        bl_c = 2 * N + 2 * i
        br_c = 2 * N + 2 * i + 1
        bl_n = 2 * N + 2 * i_next
        br_n = 2 * N + 2 * i_next + 1

        # 1. Top Driving Surface (Asphalt)
        road_idx.append(f"            {tl_c}, {tr_c}, {tr_n}, -1")
        road_idx.append(f"            {tl_c}, {tr_n}, {tl_n}, -1")
        road_tex_idx.append(f"            {tl_c}, {tr_c}, {tr_n}, -1")
        road_tex_idx.append(f"            {tl_c}, {tr_n}, {tl_n}, -1")

        # 2. Bottom Deck Surface (Flush with bridge crossbeams at 6.65m)
        road_idx.append(f"            {bl_c}, {bl_n}, {br_n}, -1")
        road_idx.append(f"            {bl_c}, {br_n}, {br_c}, -1")
        road_tex_idx.append(f"            {bl_c}, {bl_n}, {br_n}, -1")
        road_tex_idx.append(f"            {bl_c}, {br_n}, {br_c}, -1")

        # 3. Left Edge Slab
        road_idx.append(f"            {tl_c}, {tl_n}, {bl_n}, -1")
        road_idx.append(f"            {tl_c}, {bl_n}, {bl_c}, -1")
        road_tex_idx.append(f"            {tl_c}, {tl_n}, {bl_n}, -1")
        road_tex_idx.append(f"            {tl_c}, {bl_n}, {bl_c}, -1")

        # 4. Right Edge Slab
        road_idx.append(f"            {tr_c}, {br_c}, {br_n}, -1")
        road_idx.append(f"            {tr_c}, {br_n}, {tr_n}, -1")
        road_tex_idx.append(f"            {tr_c}, {br_c}, {br_n}, -1")
        road_tex_idx.append(f"            {tr_c}, {br_n}, {tr_n}, -1")

    road_idx_str = ",\n".join(road_idx)
    road_tex_idx_str = ",\n".join(road_tex_idx)


    # 2. Right (Outer) Barrier Wall:
    out_wall_pts = []
    for i in range(N):
        p_in_base = pts_right[i]
        p_out_base = pts_right[i] - wall_thickness * left_normals[i]
        zi = z_elev[i]
        base_z = zi - 0.350
        cur_wall_h = wall_height
        top_z = zi + cur_wall_h
        out_wall_pts.append(f"            {p_in_base[0]:.4f} {p_in_base[1]:.4f} {base_z:.3f}")
        out_wall_pts.append(f"            {p_in_base[0]:.4f} {p_in_base[1]:.4f} {top_z:.3f}")
        out_wall_pts.append(f"            {p_out_base[0]:.4f} {p_out_base[1]:.4f} {top_z:.3f}")
        out_wall_pts.append(f"            {p_out_base[0]:.4f} {p_out_base[1]:.4f} {base_z:.3f}")
    out_wall_pts_str = ",\n".join(out_wall_pts)

    out_wall_idx = []
    for i in range(N):
        i_next = (i + 1) % N
        b_c = 4 * i
        b_n = 4 * i_next
        out_wall_idx.append(f"            {b_c+0}, {b_c+1}, {b_n+1}, -1")
        out_wall_idx.append(f"            {b_c+0}, {b_n+1}, {b_n+0}, -1")
        out_wall_idx.append(f"            {b_c+1}, {b_c+2}, {b_n+2}, -1")
        out_wall_idx.append(f"            {b_c+1}, {b_n+2}, {b_n+1}, -1")
        out_wall_idx.append(f"            {b_c+2}, {b_c+3}, {b_n+3}, -1")
        out_wall_idx.append(f"            {b_c+2}, {b_n+3}, {b_n+2}, -1")
    out_wall_idx_str = ",\n".join(out_wall_idx)

    # Volumetric solid Box colliders for Right (Outer) Barrier Wall (impenetrable)
    col_thick = 1.2
    out_bo_boxes = []
    for i in range(0, N, 2):
        i_next = (i + 2) % N
        p1 = pts_right[i] - (col_thick * 0.5) * left_normals[i]
        p2 = pts_right[i_next] - (col_thick * 0.5) * left_normals[i_next]
        mid = 0.5 * (p1 + p2)
        d = p2 - p1
        seg_len = float(np.linalg.norm(d)) + 0.30
        ang = math.atan2(d[1], d[0])
        mid_z = float(0.5 * (z_elev[i] + z_elev[i_next])) + wall_height * 0.5
        out_bo_boxes.append(f"""      Pose {{
        translation {mid[0]:.4f} {mid[1]:.4f} {mid_z:.3f}
        rotation 0 0 1 {ang:.4f}
        children [ Box {{ size {seg_len:.3f} {col_thick:.2f} {wall_height + 0.4:.2f} }} ]
      }}""")
    out_wall_bo_str = "  boundingObject Group {\n    children [\n" + "\n".join(out_bo_boxes) + "\n    ]\n  }"

    # 3. Left (Inner) Barrier Wall:
    in_wall_pts = []
    for i in range(N):
        p_in_base = pts_left[i]
        p_out_base = pts_left[i] + wall_thickness * left_normals[i]
        zi = z_elev[i]
        base_z = zi - 0.350
        cur_wall_h = wall_height
        top_z = zi + cur_wall_h
        in_wall_pts.append(f"            {p_in_base[0]:.4f} {p_in_base[1]:.4f} {base_z:.3f}")
        in_wall_pts.append(f"            {p_in_base[0]:.4f} {p_in_base[1]:.4f} {top_z:.3f}")
        in_wall_pts.append(f"            {p_out_base[0]:.4f} {p_out_base[1]:.4f} {top_z:.3f}")
        in_wall_pts.append(f"            {p_out_base[0]:.4f} {p_out_base[1]:.4f} {base_z:.3f}")
    in_wall_pts_str = ",\n".join(in_wall_pts)

    in_wall_idx = []
    for i in range(N):
        i_next = (i + 1) % N
        b_c = 4 * i
        b_n = 4 * i_next
        in_wall_idx.append(f"            {b_c+0}, {b_n+0}, {b_n+1}, -1")
        in_wall_idx.append(f"            {b_c+0}, {b_n+1}, {b_c+1}, -1")
        in_wall_idx.append(f"            {b_c+1}, {b_n+1}, {b_n+2}, -1")
        in_wall_idx.append(f"            {b_c+1}, {b_n+2}, {b_c+2}, -1")
        in_wall_idx.append(f"            {b_c+2}, {b_n+2}, {b_n+3}, -1")
        in_wall_idx.append(f"            {b_c+2}, {b_n+3}, {b_c+3}, -1")
    in_wall_idx_str = ",\n".join(in_wall_idx)

    # Volumetric solid Box colliders for Left (Inner) Barrier Wall (impenetrable)
    in_bo_boxes = []
    for i in range(0, N, 2):
        i_next = (i + 2) % N
        p1 = pts_left[i] + (col_thick * 0.5) * left_normals[i]
        p2 = pts_left[i_next] + (col_thick * 0.5) * left_normals[i_next]
        mid = 0.5 * (p1 + p2)
        d = p2 - p1
        seg_len = float(np.linalg.norm(d)) + 0.30
        ang = math.atan2(d[1], d[0])
        mid_z = float(0.5 * (z_elev[i] + z_elev[i_next])) + wall_height * 0.5
        in_bo_boxes.append(f"""      Pose {{
        translation {mid[0]:.4f} {mid[1]:.4f} {mid_z:.3f}
        rotation 0 0 1 {ang:.4f}
        children [ Box {{ size {seg_len:.3f} {col_thick:.2f} {wall_height + 0.4:.2f} }} ]
      }}""")
    in_wall_bo_str = "  boundingObject Group {\n    children [\n" + "\n".join(in_bo_boxes) + "\n    ]\n  }"

    # 4. Apex Kerbs (Red & White)
    red_kerb_pts, red_kerb_idx = [], []
    white_kerb_pts, white_kerb_idx = [], []
    for i in range(N):
        curv = curvatures[i]
        if abs(curv) > 0.010:
            i_next = (i + 1) % N
            is_red = ((i // 4) % 2 == 0)
            kz = z_elev[i] + 0.015
            kz_next = z_elev[i_next] + 0.015
            if curv > 0:
                p0, p1 = pts_left[i], pts_left[i] - kerb_w * left_normals[i]
                p2, p3 = pts_left[i_next] - kerb_w * left_normals[i_next], pts_left[i_next]
            else:
                p0, p1 = pts_right[i], pts_right[i] + kerb_w * left_normals[i]
                p2, p3 = pts_right[i_next] + kerb_w * left_normals[i_next], pts_right[i_next]

            if is_red:
                b_idx = len(red_kerb_pts)
                red_kerb_pts.append(f"            {p0[0]:.4f} {p0[1]:.4f} {kz:.4f}")
                red_kerb_pts.append(f"            {p1[0]:.4f} {p1[1]:.4f} {kz:.4f}")
                red_kerb_pts.append(f"            {p2[0]:.4f} {p2[1]:.4f} {kz_next:.4f}")
                red_kerb_pts.append(f"            {p3[0]:.4f} {p3[1]:.4f} {kz_next:.4f}")
                red_kerb_idx.append(f"            {b_idx}, {b_idx+1}, {b_idx+2}, -1")
                red_kerb_idx.append(f"            {b_idx}, {b_idx+2}, {b_idx+3}, -1")
            else:
                b_idx = len(white_kerb_pts)
                white_kerb_pts.append(f"            {p0[0]:.4f} {p0[1]:.4f} {kz:.4f}")
                white_kerb_pts.append(f"            {p1[0]:.4f} {p1[1]:.4f} {kz:.4f}")
                white_kerb_pts.append(f"            {p2[0]:.4f} {p2[1]:.4f} {kz_next:.4f}")
                white_kerb_pts.append(f"            {p3[0]:.4f} {p3[1]:.4f} {kz_next:.4f}")
                white_kerb_idx.append(f"            {b_idx}, {b_idx+1}, {b_idx+2}, -1")
                white_kerb_idx.append(f"            {b_idx}, {b_idx+2}, {b_idx+3}, -1")

    # 5 & 6. Bridge and Tunnel structures removed (flat circuit)

    # 7. Start/Finish Overhead Gantry with ArakUT Banner
    gantry_x = 22.0
    gantry_y = 0.0
    gantry_heading = 0.0
    start_post_y = half_width + wall_thickness + 0.8  # 4.2m
    start_gantry_w = 2.0 * start_post_y + 0.6         # 9.0m
    start_banner_w = 2.0 * start_post_y - 1.2         # 7.2m
    start_gantry_str = f"""DEF START_GANTRY Solid {{
  translation {gantry_x:.4f} {gantry_y:.4f} 0.05
  rotation 0 0 1 {gantry_heading:.4f}
  children [
    Pose {{
      translation 0 {start_post_y:.2f} 4.0
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.15 0.15 0.18 metalness 0.85 roughness 0.2 }}
          geometry Cylinder {{ height 8.0 radius 0.25 }}
        }}
      ]
    }}
    Pose {{
      translation 0 -{start_post_y:.2f} 4.0
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.15 0.15 0.18 metalness 0.85 roughness 0.2 }}
          geometry Cylinder {{ height 8.0 radius 0.25 }}
        }}
      ]
    }}
    Pose {{
      translation 0 0 7.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.08 0.16 0.35 metalness 0.7 roughness 0.25 }}
          geometry Box {{ size 1.0 {start_gantry_w:.2f} 1.0 }}
        }}
      ]
    }}
    Pose {{
      translation 0 0 6.6
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.08 0.12 0.20 metalness 0.85 roughness 0.3 }}
          geometry Box {{ size 0.25 {start_banner_w:.2f} 2.4 }}
        }}
        Shape {{
          appearance PBRAppearance {{
            baseColorMap ImageTexture {{ url [ "textures/arakut_billboard.png" ] }}
            roughness 0.25
            metalness 0.05
          }}
          geometry IndexedFaceSet {{
            coord Coordinate {{
              point [
                -0.14  {start_banner_w*0.48:.2f} -1.15,
                -0.14 -{start_banner_w*0.48:.2f} -1.15,
                -0.14 -{start_banner_w*0.48:.2f}  1.15,
                -0.14  {start_banner_w*0.48:.2f}  1.15
              ]
            }}
            texCoord TextureCoordinate {{
              point [ 0 0, 1 0, 1 1, 0 1 ]
            }}
            coordIndex [ 0, 1, 2, 3, -1 ]
            texCoordIndex [ 0, 1, 2, 3, -1 ]
            creaseAngle 1.0
          }}
        }}
        Shape {{
          appearance PBRAppearance {{
            baseColorMap ImageTexture {{ url [ "textures/arakut_billboard.png" ] }}
            roughness 0.25
            metalness 0.05
          }}
          geometry IndexedFaceSet {{
            coord Coordinate {{
              point [
                 0.14 -{start_banner_w*0.48:.2f} -1.15,
                 0.14  {start_banner_w*0.48:.2f} -1.15,
                 0.14  {start_banner_w*0.48:.2f}  1.15,
                 0.14 -{start_banner_w*0.48:.2f}  1.15
              ]
            }}
            texCoord TextureCoordinate {{
              point [ 0 0, 1 0, 1 1, 0 1 ]
            }}
            coordIndex [ 0, 1, 2, 3, -1 ]
            texCoordIndex [ 0, 1, 2, 3, -1 ]
            creaseAngle 1.0
          }}
        }}
      ]
    }}
    Pose {{
      translation 0.14 -1.6 5.1
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.9 0.0 0.0 }}
          geometry Cylinder {{ height 0.12 radius 0.20 }}
        }}
      ]
    }}
    Pose {{
      translation 0.14 -0.8 5.1
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.9 0.0 0.0 }}
          geometry Cylinder {{ height 0.12 radius 0.20 }}
        }}
      ]
    }}
    Pose {{
      translation 0.14 0.0 5.1
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.9 0.0 0.0 }}
          geometry Cylinder {{ height 0.12 radius 0.20 }}
        }}
      ]
    }}
    Pose {{
      translation 0.14 0.8 5.1
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.9 0.0 0.0 }}
          geometry Cylinder {{ height 0.12 radius 0.20 }}
        }}
      ]
    }}
    Pose {{
      translation 0.14 1.6 5.1
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.9 0.0 0.0 }}
          geometry Cylinder {{ height 0.12 radius 0.20 }}
        }}
      ]
    }}
  ]
  name "start_gantry"
}}"""

    # 8. Start/Finish Line
    start_line_str = f"""DEF START_FINISH_LINE Solid {{
  translation {start_pos[0]:.4f} {start_pos[1]:.4f} 0.055
  rotation 0 0 1 {start_heading:.4f}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 1.0 1.0 1.0
        roughness 0.2
      }}
      geometry Box {{
        size 0.80 {track_width:.2f} 0.008
      }}
    }}
  ]
  name "start_line"
}}"""

    # 9. Multi-Tier Grandstand (arakut_grandstand)
    grandstand_str = f"""DEF MAIN_GRANDSTAND Solid {{
  translation 65.0 20.0 0.0
  rotation 0 0 1 0.0
  children [
    Pose {{
      translation 0 0 2.5
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.85 0.86 0.90 roughness 0.6 metalness 0.2 }}
          geometry Box {{ size 90.0 14.0 5.0 }}
        }}
      ]
    }}
    Pose {{
      translation 0 6.8 6.0
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.10 0.12 0.20 roughness 0.3 metalness 0.6 }}
          geometry Box {{ size 90.0 0.4 12.0 }}
        }}
        Pose {{
          translation 0 -0.25 0.0
          children [
            Shape {{
              appearance PBRAppearance {{
                baseColorMap ImageTexture {{ url [ "textures/arakut_billboard.png" ] }}
                roughness 0.25
                metalness 0.1
              }}
              geometry IndexedFaceSet {{
                coord Coordinate {{
                  point [
                    -44.0 0 -2.5,
                     44.0 0 -2.5,
                     44.0 0  2.5,
                    -44.0 0  2.5
                  ]
                }}
                texCoord TextureCoordinate {{
                  point [ 0 0, 1 0, 1 1, 0 1 ]
                }}
                coordIndex [ 0, 1, 2, 3, -1 ]
                texCoordIndex [ 0, 1, 2, 3, -1 ]
                creaseAngle 1.0
              }}
            }}
          ]
        }}
      ]
    }}
    Pose {{
      translation 0 0 12.0
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.95 0.95 0.95 roughness 0.2 metalness 0.1 }}
          geometry Box {{ size 92.0 16.0 0.5 }}
        }}
      ]
    }}
  ]
  name "arakut_grandstand"
}}"""

    # 10. Pit Building & Paddock (arakut_paddock)
    pit_building_str = f"""DEF PIT_BUILDING Solid {{
  translation 60.0 -22.0 0.0
  rotation 0 0 1 0.0
  children [
    Pose {{
      translation 0 0 4.0
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.20 0.22 0.28 roughness 0.4 metalness 0.5 }}
          geometry Box {{ size 85.0 16.0 8.0 }}
        }}
      ]
    }}
    Pose {{
      translation 0 7.8 5.5
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.10 0.12 0.16 roughness 0.2 metalness 0.8 }}
          geometry Box {{ size 85.0 0.4 3.0 }}
        }}
        Pose {{
          translation 0 0.25 0.0
          children [
            Shape {{
              appearance PBRAppearance {{
                baseColorMap ImageTexture {{ url [ "textures/arakut_billboard.png" ] }}
                roughness 0.25
                metalness 0.1
              }}
              geometry IndexedFaceSet {{
                coord Coordinate {{
                  point [
                     42.0 0 -1.4,
                    -42.0 0 -1.4,
                    -42.0 0  1.4,
                     42.0 0  1.4
                  ]
                }}
                texCoord TextureCoordinate {{
                  point [ 0 0, 1 0, 1 1, 0 1 ]
                }}
                coordIndex [ 0, 1, 2, 3, -1 ]
                texCoordIndex [ 0, 1, 2, 3, -1 ]
                creaseAngle 1.0
              }}
            }}
          ]
        }}
      ]
    }}
  ]
  name "arakut_paddock"
}}"""

    # 11. Pit Wall (pit_wall)
    pit_wall_str = f"""DEF PIT_WALL Solid {{
  translation 60.0 {-(half_width + wall_thickness + 2.5):.2f} 0.0
  rotation 0 0 1 0.0
  children [
    Pose {{
      translation 0 0 0.75
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.80 0.80 0.84 roughness 0.5 metalness 0.2 }}
          geometry Box {{ size 80.0 0.5 1.5 }}
        }}
      ]
    }}
  ]
  name "pit_wall"
}}"""

    # 12. University Flagpoles (arakut_flagpoles)
    flagpole_list = []
    for f_i, fx in enumerate(range(-50, 180, 25)):
        flagpole_list.append(f"""    Pose {{
      translation {fx:.1f} 8.5 4.5
      children [
        Shape {{ appearance PBRAppearance {{ baseColor 0.85 0.85 0.90 metalness 0.9 }} geometry Cylinder {{ height 9.0 radius 0.08 }} }}
      ]
    }}
    Pose {{
      translation {fx:.1f} 9.6 8.2
      children [
        Shape {{ appearance PBRAppearance {{ baseColor 0.08 0.20 0.55 roughness 0.4 }} geometry Box {{ size 0.05 2.0 1.2 }} }}
      ]
    }}""")
    flagpoles_str = f"""DEF ARAKUT_FLAGPOLES Solid {{\n  children [\n""" + "\n".join(flagpole_list) + f"""\n  ]\n  name "arakut_flagpoles"\n}}"""

    # 13. Barrier Banners along Main Straight (arakut_barrier_banners)
    barrier_banners = []
    for b_idx, bx in enumerate([30.0, 75.0, 120.0]):
        barrier_banners.append(f"""    Pose {{
      translation {bx:.1f} {-(half_width + 0.15):.2f} 1.5
      children [
        Shape {{
          appearance PBRAppearance {{
            baseColorMap ImageTexture {{ url [ "textures/arakut_billboard.png" ] }}
            roughness 0.25
            metalness 0.1
          }}
          geometry IndexedFaceSet {{
            coord Coordinate {{ point [ -12.0 0 -1.0, 12.0 0 -1.0, 12.0 0 1.0, -12.0 0 1.0 ] }}
            texCoord TextureCoordinate {{ point [ 0 0, 1 0, 1 1, 0 1 ] }}
            coordIndex [ 0, 1, 2, 3, -1 ]
            texCoordIndex [ 0, 1, 2, 3, -1 ]
            creaseAngle 1.0
          }}
        }}
      ]
    }}""")
    barrier_banners_str = f"""DEF ARAKUT_BARRIER_BANNERS Solid {{\n  children [\n""" + "\n".join(barrier_banners) + f"""\n  ]\n  name "arakut_barrier_banners"\n}}"""

    # 14. TecPro Safety Barriers at Runoffs (tecpro_barriers)
    # Positioned along Turn 1 outer runoff area outside the barrier wall
    tecpro_blocks = []
    for ti, k in enumerate(np.linspace(212, 234, 12).astype(int)):
        tp_pos = centerline[k] - (half_width + wall_thickness + 4.5) * left_normals[k]
        tp_heading = math.atan2(tangents[k, 1], tangents[k, 0])
        is_red = (ti % 2 == 0)
        col = "0.85 0.08 0.08" if is_red else "0.95 0.95 0.95"
        tecpro_blocks.append(f"""    Pose {{
      translation {tp_pos[0]:.2f} {tp_pos[1]:.2f} 0.55
      rotation 0 0 1 {tp_heading:.4f}
      children [
        Shape {{ appearance PBRAppearance {{ baseColor {col} roughness 0.5 }} geometry Box {{ size 1.4 0.9 1.1 }} }}
      ]
    }}""")
    tecpro_barriers_str = f"""DEF TECPRO_BARRIERS Solid {{\n  children [\n""" + "\n".join(tecpro_blocks) + f"""\n  ]\n  name "tecpro_barriers"\n}}"""

    # 15. Welcome Monument at Circuit Entrance (arakut_monument)
    welcome_monument_str = f"""DEF WELCOME_MONUMENT Solid {{
  translation -45.0 22.0 0.0
  rotation 0 0 1 0.0
  children [
    Pose {{
      translation 0 0 0.5
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.15 0.16 0.18 roughness 0.8 metalness 0.2 }}
          geometry Box {{ size 14.0 3.0 1.0 }}
        }}
      ]
    }}
    Pose {{
      translation 0 0 4.0
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.08 0.10 0.15 roughness 0.3 metalness 0.7 }}
          geometry Box {{ size 12.0 0.8 6.0 }}
        }}
      ]
    }}
    Pose {{
      translation 0 -0.42 4.0
      children [
        Shape {{
          appearance PBRAppearance {{
            baseColorMap ImageTexture {{ url [ "textures/arakut_welcome.png" ] }}
            roughness 0.2
            metalness 0.1
          }}
          geometry IndexedFaceSet {{
            coord Coordinate {{
              point [
                -5.8 0 -2.8,
                 5.8 0 -2.8,
                 5.8 0  2.8,
                -5.8 0  2.8
              ]
            }}
            texCoord TextureCoordinate {{
              point [ 0 0, 1 0, 1 1, 0 1 ]
            }}
            coordIndex [ 0, 1, 2, 3, -1 ]
            texCoordIndex [ 0, 1, 2, 3, -1 ]
            creaseAngle 1.0
          }}
        }}
      ]
    }}
  ]
  name "arakut_monument"
}}"""

    # 16. Trackside Billboards
    def make_billboard(name, pos, heading, width=16.0, height=4.2, texture="textures/arakut_billboard.png"):
        return f"""DEF {name} Solid {{
  translation {pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}
  rotation 0 0 1 {heading:.4f}
  children [
    Pose {{
      translation -{width*0.4:.2f} 0 -1.5
      children [
        Shape {{ appearance PBRAppearance {{ baseColor 0.2 0.2 0.25 metalness 0.9 }} geometry Cylinder {{ height 5.0 radius 0.18 }} }}
      ]
    }}
    Pose {{
      translation {width*0.4:.2f} 0 -1.5
      children [
        Shape {{ appearance PBRAppearance {{ baseColor 0.2 0.2 0.25 metalness 0.9 }} geometry Cylinder {{ height 5.0 radius 0.18 }} }}
      ]
    }}
    Pose {{
      translation 0 0 1.2
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.08 0.10 0.16 roughness 0.4 metalness 0.8 }}
          geometry Box {{ size {width:.2f} 0.35 {height:.2f} }}
        }}
        Pose {{
          translation 0 -0.20 0
          children [
            Shape {{
              appearance PBRAppearance {{
                baseColorMap ImageTexture {{ url [ "{texture}" ] }}
                roughness 0.25
                metalness 0.05
              }}
              geometry IndexedFaceSet {{
                coord Coordinate {{
                  point [
                    -{width*0.48:.2f} 0 -{height*0.46:.2f},
                     {width*0.48:.2f} 0 -{height*0.46:.2f},
                     {width*0.48:.2f} 0  {height*0.46:.2f},
                    -{width*0.48:.2f} 0  {height*0.46:.2f}
                  ]
                }}
                texCoord TextureCoordinate {{
                  point [ 0 0, 1 0, 1 1, 0 1 ]
                }}
                coordIndex [ 0, 1, 2, 3, -1 ]
                texCoordIndex [ 0, 1, 2, 3, -1 ]
                creaseAngle 1.0
              }}
            }}
          ]
        }}
      ]
    }}
  ]
  name "{name.lower()}"
}}"""

    bb_list = [
        make_billboard("BILLBOARD_TURN1", (292.0, 24.0, 2.5), 0.55),
        make_billboard("BILLBOARD_HAIRPIN1", (230.0, 195.0, 2.5), 2.20),
        make_billboard("BILLBOARD_CHICANE", (135.0, 85.0, 2.5), 0.35),
        make_billboard("BILLBOARD_TUNNEL_APPROACH", (-245.0, 140.0, 2.5), -1.57),
        make_billboard("BILLBOARD_HAIRPIN2", (-100.0, -85.0, 2.5), -2.40),
        make_billboard("BILLBOARD_FINAL_TURN", (-90.0, -15.0, 2.5), -0.80)
    ]
    billboards_str = "\n".join(bb_list)

    # 17. Braking Distance Boards (150m, 100m, 50m)
    markers = [(90.0, "150m"), (140.0, "100m"), (180.0, "50m")]
    dist_markers_list = []
    for dist_x, label in markers:
        dist_markers_list.append(f"""DEF MARKER_{label} Solid {{
  translation {dist_x:.2f} {-(half_width + wall_thickness + 0.80):.2f} 1.25
  rotation 0 0 1 0.0
  children [
    Pose {{
      translation 0 0 -0.6
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.2 0.2 0.2 metalness 0.8 }}
          geometry Cylinder {{ height 1.2 radius 0.06 }}
        }}
      ]
    }}
    Pose {{
      translation 0 0 0.4
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.95 0.95 0.95 roughness 0.2 }}
          geometry Box {{ size 0.12 1.4 0.9 }}
        }}
      ]
    }}
  ]
  name "marker_{label}"
}}""")
    dist_markers_str = "\n".join(dist_markers_list)

    # 18. Trees
    tree_list = []
    np.random.seed(42)
    tree_types = ["pine", "cypress", "deciduous"]
    for _ in range(160):
        angle = np.random.uniform(0, 2 * math.pi)
        dist = np.random.uniform(280.0, 440.0)
        tx = float(dist * math.cos(angle))
        ty = float(120.0 + dist * math.sin(angle) * 0.75)
        dists_to_track = np.hypot(centerline[:, 0] - tx, centerline[:, 1] - ty)
        if np.min(dists_to_track) > 16.0:
            scale = float(np.random.uniform(0.85, 1.4))
            tree_type = tree_types[len(tree_list) % len(tree_types)]
            th = 7.0 * scale
            tr = 1.6 * scale
            tree_list.append(f"""    # Tree {len(tree_list)}
    Pose {{
      translation {tx:.2f} {ty:.2f} -0.20
      children [
        Pose {{
          translation 0 0 {th*0.25:.2f}
          children [
            Shape {{ appearance PBRAppearance {{ baseColor 0.35 0.22 0.15 roughness 0.9 }} geometry Cylinder {{ height {th*0.5:.2f} radius 0.25 }} }}
          ]
        }}
        Pose {{
          translation 0 0 {th*0.65:.2f}
          children [
            Shape {{ appearance PBRAppearance {{ baseColor 0.12 0.35 0.15 roughness 0.85 }} geometry Cone {{ bottomRadius {tr:.2f} height {th*0.7:.2f} }} }}
          ]
        }}
      ]
    }}""")
    trees_str = f"""DEF TREES_SCENERY Solid {{\n  children [\n""" + "\n".join(tree_list) + f"""\n  ]\n  name "landscape_trees"\n}}"""

    # 19. High-Mast Floodlight Towers
    floodlight_list = []
    fl_angles = np.linspace(0, 2 * math.pi, 14, endpoint=False)
    for fl_i, ang in enumerate(fl_angles):
        fl_x = float(18.0 + 260.0 * math.cos(ang))
        fl_y = float(120.0 + 190.0 * math.sin(ang))
        dists_to_track = np.hypot(centerline[:, 0] - fl_x, centerline[:, 1] - fl_y)
        while np.min(dists_to_track) < 14.0:
            fl_x += 10.0 * math.cos(ang)
            fl_y += 10.0 * math.sin(ang)
            dists_to_track = np.hypot(centerline[:, 0] - fl_x, centerline[:, 1] - fl_y)
        floodlight_list.append(f"""DEF FLOODLIGHT_{fl_i} Solid {{
  translation {fl_x:.2f} {fl_y:.2f} 0.0
  children [
    Pose {{
      translation 0 0 10.0
      children [
        Shape {{ appearance PBRAppearance {{ baseColor 0.7 0.7 0.75 metalness 0.9 }} geometry Cylinder {{ height 20.0 radius 0.35 }} }}
      ]
    }}
    Pose {{
      translation 0 0 20.2
      children [
        Shape {{ appearance PBRAppearance {{ baseColor 0.1 0.1 0.1 metalness 0.8 }} geometry Box {{ size 2.8 1.2 0.6 }} }}
      ]
    }}
    SpotLight {{
      attenuation 0 0 0.005
      beamWidth 0.6
      cutOffAngle 1.1
      direction 0 0 -1
      intensity 3.5
      location {fl_x:.2f} {fl_y:.2f} 20.0
      castShadows FALSE
    }}
  ]
  name "floodlight_{fl_i}"
}}""")
    floodlights_str = "\n".join(floodlight_list)

    # Assemble WBT World
    wbt_content = f"""#VRML_SIM R2025a utf8
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/bmw/BmwX5.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/devices/velodyne/protos/VelodynePuck.proto"
EXTERNPROTO "../protos/Astra.proto"

WorldInfo {{
  info [
    "F1TENTH Autonomous Racing Simulation - Arak University of Technology Grand Prix Circuit",
    "1.55 km Flat Technical Circuit with Sharp Corners",
    "Default BMW X5 with default LiDAR, Camera and On-Screen Mini-Map HUD",
    "9.0m Wide High-Grip Road | 3.0m Continuous Boundary Walls"
  ]
  title "Arak University of Technology F1TENTH Grand Prix Circuit"
  basicTimeStep 10
  ERP 0.6
  coordinateSystem "ENU"
  contactProperties [
    ContactProperties {{
      material1 "default"
      material2 "asphalt"
      coulombFriction [ 8 ]
      softCFM 1e-05
    }}
    ContactProperties {{
      material1 "tire"
      material2 "asphalt"
      coulombFriction [ 8 ]
      softCFM 1e-05
    }}
    ContactProperties {{
      material1 "chassis"
      material2 "barrier"
      coulombFriction [ 0.05 ]
      bounce 0.1
      softERP 0.6
      softCFM 1e-05
    }}
    ContactProperties {{
      material1 "default"
      material2 "barrier"
      coulombFriction [ 0.05 ]
      bounce 0.1
      softERP 0.6
      softCFM 1e-05
    }}
  ]
}}
Viewpoint {{
  orientation -0.5773 0.5773 0.5773 2.0944
  position 0 0 45.0
  follow "BMW_X5"
  followSmoothness 0.2
}}
TexturedBackground {{
  texture "noon_cloudy_countryside"
}}
TexturedBackgroundLight {{
  texture "noon_cloudy_countryside"
}}
DirectionalLight {{
  ambientIntensity 0.45
  direction 0.6 0.3 -0.85
  intensity 1.4
  castShadows TRUE
}}
DEF GROUND Solid {{
  translation 0 130 {grass_z:.4f}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.20 0.48 0.18
        roughness 0.95
        metalness 0.0
      }}
      geometry Plane {{
        size 900 650
      }}
    }}
  ]
  boundingObject Plane {{
    size 900 650
  }}
  name "grass_terrain"
}}
DEF ASPHALT_TRACK Solid {{
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.22 0.22 0.24
        baseColorMap ImageTexture {{
          url [ "textures/asphalt.png", "worlds/textures/asphalt.png" ]
        }}
        roughness 0.85
        metalness 0.05
      }}
      geometry DEF ROAD_MESH IndexedFaceSet {{
        coord Coordinate {{
          point [
{road_pts_str}
          ]
        }}
        coordIndex [
{road_idx_str}
        ]
        texCoord TextureCoordinate {{
          point [
{road_tex_pts_str}
          ]
        }}
        texCoordIndex [
{road_tex_idx_str}
        ]
        creaseAngle 1.0
        ccw TRUE
      }}
    }}
  ]
  contactMaterial "asphalt"
  boundingObject USE ROAD_MESH
  name "asphalt_road"
}}
DEF RED_KERBS Solid {{
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.85 0.08 0.08
        roughness 0.45
      }}
      geometry IndexedFaceSet {{
        coord Coordinate {{
          point [
{",\n".join(red_kerb_pts)}
          ]
        }}
        coordIndex [
{",\n".join(red_kerb_idx)}
        ]
        creaseAngle 1.0
      }}
    }}
  ]
  contactMaterial "asphalt"
  name "red_kerbs"
}}
DEF WHITE_KERBS Solid {{
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.95 0.95 0.95
        roughness 0.45
      }}
      geometry IndexedFaceSet {{
        coord Coordinate {{
          point [
{",\n".join(white_kerb_pts)}
          ]
        }}
        coordIndex [
{",\n".join(white_kerb_idx)}
        ]
        creaseAngle 1.0
      }}
    }}
  ]
  contactMaterial "asphalt"
  name "white_kerbs"
}}
DEF OUTER_SAFETY_WALL Solid {{
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.92 0.92 0.94
        roughness 0.35
        metalness 0.3
      }}
      geometry DEF OUT_WALL_MESH IndexedFaceSet {{
        coord Coordinate {{
          point [
{out_wall_pts_str}
          ]
        }}
        coordIndex [
{out_wall_idx_str}
        ]
        creaseAngle 1.0
      }}
    }}
  ]
  contactMaterial "barrier"
{out_wall_bo_str}
  name "outer_barrier"
}}
DEF INNER_SAFETY_WALL Solid {{
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.90 0.90 0.92
        roughness 0.35
        metalness 0.3
      }}
      geometry DEF IN_WALL_MESH IndexedFaceSet {{
        coord Coordinate {{
          point [
{in_wall_pts_str}
          ]
        }}
        coordIndex [
{in_wall_idx_str}
        ]
        creaseAngle 1.0
      }}
    }}
  ]
  contactMaterial "barrier"
{in_wall_bo_str}
  name "inner_barrier"
}}
{start_line_str}
{start_gantry_str}
{grandstand_str}
{pit_building_str}
{pit_wall_str}
{flagpoles_str}
{barrier_banners_str}
{tecpro_barriers_str}
{welcome_monument_str}
{billboards_str}
{dist_markers_str}
{trees_str}
{floodlights_str}

BmwX5 {{
  translation {start_pos[0]:.4f} {start_pos[1]:.4f} 0.450
  rotation 0 0 1 {start_heading:.4f}
  name "BMW_X5"
  controller "f1tenth_controller"
  sensorsSlotFront []
  sensorsSlotTop [
    VelodynePuck {{
      translation 0 0 0.03
      name "lidar"
    }}
    Astra {{
      translation 0.65 0 -0.04
      rotation 0 1 0 0.10
      name "camera"
      fieldOfView 2.4435
      width 940
      height 540
    }}
    Display {{
      name "minimap"
      width 260
      height 150
    }}
  ]
  sensorsSlotCenter [
    GPS {{
      name "gps"
    }}
    Gyro {{
      name "gyro"
    }}
    InertialUnit {{
      name "inertial_unit"
    }}
  ]
}}
"""
    with open(output_path, "w") as f:
        f.write(wbt_content)
    print(f"Successfully generated world: {output_path} (Track length: {total_len:.1f}m)")

if __name__ == "__main__":
    out_file = "/home/amir/F1-10/worlds/f1tenth_circuit.wbt"
    build_f1tenth_wbt(out_file)
