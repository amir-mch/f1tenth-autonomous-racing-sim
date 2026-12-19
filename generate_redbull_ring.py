#!/usr/bin/env python3
"""
Enhanced Red Bull Ring (Spielberg) F1 Grand Prix World Generator for Webots R2025a
Features:
- Full-sized Formula 1 circuit: 10.0m track width, ~1000m lap length
- Realistic tall safety barriers (2.0m height with catch-fences)
- BMW X3 SUV with high-performance 2D LiDAR (1080 beams, 270 deg, 100m range), Camera, GPS & IMU
- Beautiful F1 Grand Prix environment:
  - 80+ Alpine pine and cypress trees
  - 70-meter spectator grandstands with multi-tier seating and canopy roof
  - Multi-story Pit building and team garages
  - 14 F1 track-side sponsor billboards (Red Bull, Pirelli, Rolex, Mobil 1, DHL)
  - Formula 1 braking distance markers (150m, 100m, 50m)
  - Red & white apex kerbs and asphalt run-offs
  - Start/finish gantry with 5 red start lights
"""

import os
import math
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d

def generate_track_geometry(map_png_path, map_yaml_res=0.05796, ox=-84.85359914210505, oy=-36.30299725862132, n_samples=720, scale=2.8, track_width=9.0):
    img = cv2.imread(map_png_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Could not load {map_png_path}")
    
    H, W = img.shape
    walls = (img < 50).astype(np.uint8) * 255
    contours, _ = cv2.findContours(walls, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
    
    c_out = contours[1].reshape(-1, 2).astype(np.float64)
    c_in = contours[2].reshape(-1, 2).astype(np.float64)
    
    w_out = np.column_stack([ox + c_out[:, 0] * map_yaml_res, oy + (H - 1 - c_out[:, 1]) * map_yaml_res])
    w_in = np.column_stack([ox + c_in[:, 0] * map_yaml_res, oy + (H - 1 - c_in[:, 1]) * map_yaml_res])
    
    # Align start near (0, 0)
    idx_start = np.argmin(np.linalg.norm(w_out, axis=1))
    w_out = np.roll(w_out, -idx_start, axis=0)
    if (w_out[10] - w_out[0])[0] > 0:
        w_out = np.flip(w_out, axis=0)
        
    diffs = np.diff(w_out, axis=0, append=w_out[:1])
    cum_dist = np.concatenate([[0], np.cumsum(np.sqrt((diffs**2).sum(axis=1)))])
    s_eval = np.linspace(0, cum_dist[-1], n_samples, endpoint=False)
    out_x = np.interp(s_eval, cum_dist, np.append(w_out[:, 0], w_out[0, 0]))
    out_y = np.interp(s_eval, cum_dist, np.append(w_out[:, 1], w_out[0, 1]))
    res_out = np.column_stack([out_x, out_y])
    
    from scipy.spatial import cKDTree
    _, in_indices = cKDTree(w_in).query(res_out)
    res_in = w_in[in_indices]
    
    # Raw centerline shifted so start point is (0, 0)
    centerline_raw = 0.5 * (res_out + res_in)
    start_pt = np.copy(centerline_raw[0])
    centerline_scaled = (centerline_raw - start_pt) * scale
    
    # Apply Gaussian smoothing to guarantee wide, smooth turning radiuses for BMW
    centerline = gaussian_filter1d(centerline_scaled, sigma=5, mode='wrap', axis=0)
    
    # Tangents and Normals
    diffs_c = np.diff(centerline, axis=0, append=centerline[:1])
    tangents = diffs_c / np.linalg.norm(diffs_c, axis=1, keepdims=True)
    # Normal pointing right (towards outer edge)
    normals = np.column_stack([tangents[:, 1], -tangents[:, 0]])
    
    # Track edges with specified wide track width
    half_w = track_width / 2.0
    pts_inner = centerline - half_w * normals
    pts_outer = centerline + half_w * normals
    
    # Compute curvature
    curvatures = np.zeros(n_samples)
    for i in range(n_samples):
        i_prev = (i - 1) % n_samples
        i_next = (i + 1) % n_samples
        a_prev = np.arctan2(tangents[i_prev, 1], tangents[i_prev, 0])
        a_curr = np.arctan2(tangents[i, 1], tangents[i, 0])
        diff = (a_curr - a_prev + np.pi) % (2 * np.pi) - np.pi
        curvatures[i] = diff
        
    return pts_inner, pts_outer, centerline, tangents, normals, curvatures

def build_wbt_world(res_in, res_out, centerline, tangents, normals, curvatures, output_path, track_width=9.0):
    N = len(res_in)
    half_w = track_width / 2.0
    wall_height = 2.00        # Tall 2-meter safety barriers with catch fences
    wall_thickness = 0.18     # Solid concrete base
    kerb_w = 0.90             # Wide F1 rumble strips
    
    start_pos = centerline[0]
    start_tangent = tangents[0]
    start_heading = np.arctan2(start_tangent[1], start_tangent[0])
    
    # 1. Road Surface (Continuous 3D Solid Asphalt Slab with High-Res UV Mapping)
    road_pts = []
    # Points 0 to 2*N-1: Top driving surface at Z = +0.050m
    for i in range(N):
        road_pts.append(f"            {res_in[i, 0]:.4f} {res_in[i, 1]:.4f} 0.0500")
        road_pts.append(f"            {res_out[i, 0]:.4f} {res_out[i, 1]:.4f} 0.0500")
    # Points 2*N to 4*N-1: Bottom slab surface at Z = -0.300m
    for i in range(N):
        road_pts.append(f"            {res_in[i, 0]:.4f} {res_in[i, 1]:.4f} -0.3000")
        road_pts.append(f"            {res_out[i, 0]:.4f} {res_out[i, 1]:.4f} -0.3000")
    road_pts_str = ",\n".join(road_pts)

    # UV Texture coordinates for crisp racing asphalt tiling
    cum_s = 0.0
    s_positions = [0.0]
    for i in range(1, N):
        ds = np.linalg.norm(centerline[i] - centerline[i-1])
        cum_s += ds
        s_positions.append(cum_s)

    road_tex_pts = []
    for i in range(N):
        v = s_positions[i] / 3.0
        road_tex_pts.append(f"            0.0000 {v:.4f}")
        road_tex_pts.append(f"            2.0000 {v:.4f}")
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

        # 2. Bottom Deck Surface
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

    # 2. Outer Safety Wall (Continuous Barrier from -0.30m to +2.05m)
    out_wall_pts = []
    for i in range(N):
        p_inner_base = res_out[i]
        p_outer_base = res_out[i] + wall_thickness * normals[i]
        out_wall_pts.append(f"            {p_inner_base[0]:.4f} {p_inner_base[1]:.4f} -0.300")
        out_wall_pts.append(f"            {p_inner_base[0]:.4f} {p_inner_base[1]:.4f} {0.050 + wall_height:.3f}")
        out_wall_pts.append(f"            {p_outer_base[0]:.4f} {p_outer_base[1]:.4f} {0.050 + wall_height:.3f}")
        out_wall_pts.append(f"            {p_outer_base[0]:.4f} {p_outer_base[1]:.4f} -0.300")
    out_wall_pts_str = ",\n".join(out_wall_pts)

    out_wall_idx = []
    for i in range(N):
        i_next = (i + 1) % N
        b_c = 4 * i
        b_n = 4 * i_next
        # Face facing track:
        out_wall_idx.append(f"            {b_c+0}, {b_n+0}, {b_n+1}, -1")
        out_wall_idx.append(f"            {b_c+0}, {b_n+1}, {b_c+1}, -1")
        # Top face:
        out_wall_idx.append(f"            {b_c+1}, {b_n+1}, {b_n+2}, -1")
        out_wall_idx.append(f"            {b_c+1}, {b_n+2}, {b_c+2}, -1")
        # Back face:
        out_wall_idx.append(f"            {b_c+2}, {b_n+2}, {b_n+3}, -1")
        out_wall_idx.append(f"            {b_c+2}, {b_n+3}, {b_c+3}, -1")
    out_wall_idx_str = ",\n".join(out_wall_idx)

    # Volumetric solid Box colliders for Outer Safety Wall (impenetrable)
    col_thick = 1.2
    out_bo_boxes = []
    for i in range(0, N, 2):
        i_next = (i + 2) % N
        p1 = res_out[i] + (col_thick * 0.5) * normals[i]
        p2 = res_out[i_next] + (col_thick * 0.5) * normals[i_next]
        mid = 0.5 * (p1 + p2)
        d = p2 - p1
        seg_len = float(np.linalg.norm(d)) + 0.30
        ang = math.atan2(d[1], d[0])
        out_bo_boxes.append(f"""      Pose {{
        translation {mid[0]:.4f} {mid[1]:.4f} {0.050 + wall_height * 0.5:.3f}
        rotation 0 0 1 {ang:.4f}
        children [ Box {{ size {seg_len:.3f} {col_thick:.2f} {wall_height + 0.4:.2f} }} ]
      }}""")
    out_wall_bo_str = "  boundingObject Group {\n    children [\n" + "\n".join(out_bo_boxes) + "\n    ]\n  }"

    # 3. Inner Safety Wall (Continuous Barrier from -0.30m to +2.05m)
    in_wall_pts = []
    for i in range(N):
        p_inner_base = res_in[i]
        p_outer_base = res_in[i] - wall_thickness * normals[i]
        in_wall_pts.append(f"            {p_inner_base[0]:.4f} {p_inner_base[1]:.4f} -0.300")
        in_wall_pts.append(f"            {p_inner_base[0]:.4f} {p_inner_base[1]:.4f} {0.050 + wall_height:.3f}")
        in_wall_pts.append(f"            {p_outer_base[0]:.4f} {p_outer_base[1]:.4f} {0.050 + wall_height:.3f}")
        in_wall_pts.append(f"            {p_outer_base[0]:.4f} {p_outer_base[1]:.4f} -0.300")
    in_wall_pts_str = ",\n".join(in_wall_pts)

    in_wall_idx = []
    for i in range(N):
        i_next = (i + 1) % N
        b_c = 4 * i
        b_n = 4 * i_next
        # Face facing track:
        in_wall_idx.append(f"            {b_c+0}, {b_n+0}, {b_n+1}, -1")
        in_wall_idx.append(f"            {b_c+0}, {b_n+1}, {b_c+1}, -1")
        # Top face:
        in_wall_idx.append(f"            {b_c+1}, {b_n+1}, {b_n+2}, -1")
        in_wall_idx.append(f"            {b_c+1}, {b_n+2}, {b_c+2}, -1")
        # Back face:
        in_wall_idx.append(f"            {b_c+2}, {b_n+2}, {b_n+3}, -1")
        in_wall_idx.append(f"            {b_c+2}, {b_n+3}, {b_c+3}, -1")
    in_wall_idx_str = ",\n".join(in_wall_idx)

    # Volumetric solid Box colliders for Inner Safety Wall (impenetrable)
    in_bo_boxes = []
    for i in range(0, N, 2):
        i_next = (i + 2) % N
        p1 = res_in[i] - (col_thick * 0.5) * normals[i]
        p2 = res_in[i_next] - (col_thick * 0.5) * normals[i_next]
        mid = 0.5 * (p1 + p2)
        d = p2 - p1
        seg_len = float(np.linalg.norm(d)) + 0.30
        ang = math.atan2(d[1], d[0])
        in_bo_boxes.append(f"""      Pose {{
        translation {mid[0]:.4f} {mid[1]:.4f} {0.050 + wall_height * 0.5:.3f}
        rotation 0 0 1 {ang:.4f}
        children [ Box {{ size {seg_len:.3f} {col_thick:.2f} {wall_height + 0.4:.2f} }} ]
      }}""")
    in_wall_bo_str = "  boundingObject Group {\n    children [\n" + "\n".join(in_bo_boxes) + "\n    ]\n  }"

    # 4. Apex Kerbs (Red & White at Z = +0.065m)
    red_kerb_pts, red_kerb_idx = [], []
    white_kerb_pts, white_kerb_idx = [], []
    for i in range(N):
        curv = curvatures[i]
        if abs(curv) > 0.008:
            i_next = (i + 1) % N
            is_red = ((i // 4) % 2 == 0)
            p0 = res_in[i]
            p1 = res_in[i] + kerb_w * normals[i]
            p2 = res_in[i_next] + kerb_w * normals[i_next]
            p3 = res_in[i_next]

            if is_red:
                b = len(red_kerb_pts)
                red_kerb_pts.extend([f"            {p0[0]:.4f} {p0[1]:.4f} 0.0650",
                                     f"            {p1[0]:.4f} {p1[1]:.4f} 0.0650",
                                     f"            {p2[0]:.4f} {p2[1]:.4f} 0.0650",
                                     f"            {p3[0]:.4f} {p3[1]:.4f} 0.0650"])
                red_kerb_idx.extend([f"            {b}, {b+1}, {b+2}, -1", f"            {b}, {b+2}, {b+3}, -1"])
            else:
                b = len(white_kerb_pts)
                white_kerb_pts.extend([f"            {p0[0]:.4f} {p0[1]:.4f} 0.0650",
                                       f"            {p1[0]:.4f} {p1[1]:.4f} 0.0650",
                                       f"            {p2[0]:.4f} {p2[1]:.4f} 0.0650",
                                       f"            {p3[0]:.4f} {p3[1]:.4f} 0.0650"])
                white_kerb_idx.extend([f"            {b}, {b+1}, {b+2}, -1", f"            {b}, {b+2}, {b+3}, -1"])

    # 5. Grandstand along Start/Finish Straight
    # Located on outer side of straight (y < 0, near x=0)
    gs_center = start_pos + 12.0 * normals[0] - 15.0 * tangents[0]
    gs_heading = start_heading
    
    grandstand_str = f"""DEF MAIN_GRANDSTAND Solid {{
  translation {gs_center[0]:.4f} {gs_center[1]:.4f} 0.0
  rotation 0 0 1 {gs_heading:.4f}
  children [
    # Tier 1 Seating
    Pose {{
      translation 0 0 0.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.85 0.1 0.1 roughness 0.4 }}
          geometry Box {{ size 70 3.0 1.6 }}
        }}
      ]
    }}
    # Tier 2 Seating
    Pose {{
      translation 0 2.5 1.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.1 0.25 0.7 roughness 0.4 }}
          geometry Box {{ size 70 3.0 2.0 }}
        }}
      ]
    }}
    # Tier 3 Seating
    Pose {{
      translation 0 5.0 2.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.85 0.1 0.1 roughness 0.4 }}
          geometry Box {{ size 70 3.0 2.0 }}
        }}
      ]
    }}
    # Tier 4 Seating
    Pose {{
      translation 0 7.5 3.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.1 0.25 0.7 roughness 0.4 }}
          geometry Box {{ size 70 3.0 2.0 }}
        }}
      ]
    }}
    # Grandstand Canopy Roof
    Pose {{
      translation 0 3.5 6.8
      rotation 1 0 0 0.15
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.95 0.95 0.98 metalness 0.8 roughness 0.2 }}
          geometry Box {{ size 74 12.0 0.25 }}
        }}
      ]
    }}
    # Roof Support Pillars
    Pose {{
      translation -32 8.0 3.4
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.2 0.2 0.25 metalness 0.9 }}
          geometry Cylinder {{ height 6.8 radius 0.25 }}
        }}
      ]
    }}
    Pose {{
      translation 32 8.0 3.4
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.2 0.2 0.25 metalness 0.9 }}
          geometry Cylinder {{ height 6.8 radius 0.25 }}
        }}
      ]
    }}
  ]
  name "main_grandstand"
}}"""

    # 6. Pit Lane Building & Garages
    # Located on inner side of straight
    pit_center = start_pos - 14.0 * normals[0] - 10.0 * tangents[0]
    pit_building_str = f"""DEF PIT_BUILDING Solid {{
  translation {pit_center[0]:.4f} {pit_center[1]:.4f} 0.0
  rotation 0 0 1 {gs_heading:.4f}
  children [
    # Ground Floor Garages
    Pose {{
      translation 0 0 2.5
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.88 0.88 0.90 roughness 0.3 }}
          geometry Box {{ size 80 12 5.0 }}
        }}
      ]
    }}
    # Garage Bay Doors (Grey Rollers)
    Pose {{
      translation 0 6.02 1.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.2 0.2 0.25 metalness 0.8 roughness 0.4 }}
          geometry Box {{ size 72 0.1 3.2 }}
        }}
      ]
    }}
    # Second Floor VIP Skybox & Race Control (Glass & Steel)
    Pose {{
      translation 0 0 6.5
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.1 0.2 0.35 metalness 0.9 roughness 0.1 transparency 0.2 }}
          geometry Box {{ size 76 10 3.0 }}
        }}
      ]
    }}
    # Race Control Observation Tower
    Pose {{
      translation -34 0 9.5
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.85 0.1 0.1 metalness 0.7 roughness 0.2 }}
          geometry Box {{ size 10 10 3.0 }}
        }}
      ]
    }}
  ]
  name "pit_building"
}}"""

    # 7. Trees Generator (Pine Trees across hills and infield)
    trees_list = []
    np.random.seed(42)
    # Generate 70 trees placed in realistic spectator/hill areas
    tree_coords = []
    # Clusters in infield
    for _ in range(35):
        # Sample near inner points with offset
        idx = np.random.randint(0, N)
        dist = np.random.uniform(16.0, 55.0)
        pos = res_in[idx] - dist * normals[idx]
        tree_coords.append((pos[0], pos[1], np.random.uniform(0.9, 1.4)))
        
    # Clusters along outer hills
    for _ in range(35):
        idx = np.random.randint(0, N)
        dist = np.random.uniform(16.0, 60.0)
        pos = res_out[idx] + dist * normals[idx]
        tree_coords.append((pos[0], pos[1], np.random.uniform(0.9, 1.5)))

    for i, (tx, ty, tscale) in enumerate(tree_coords):
        trees_list.append(f"""DEF PINE_TREE_{i} Solid {{
  translation {tx:.2f} {ty:.2f} 0.0
  children [
    Pose {{
      translation 0 0 {1.2*tscale:.2f}
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.35 0.22 0.12 roughness 0.9 }}
          geometry Cylinder {{ height {2.4*tscale:.2f} radius {0.20*tscale:.2f} }}
        }}
      ]
    }}
    Pose {{
      translation 0 0 {3.0*tscale:.2f}
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.08 0.30 0.12 roughness 0.8 }}
          geometry Cone {{ bottomRadius {1.8*tscale:.2f} height {2.8*tscale:.2f} }}
        }}
      ]
    }}
    Pose {{
      translation 0 0 {4.5*tscale:.2f}
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.10 0.36 0.14 roughness 0.8 }}
          geometry Cone {{ bottomRadius {1.4*tscale:.2f} height {2.4*tscale:.2f} }}
        }}
      ]
    }}
    Pose {{
      translation 0 0 {5.8*tscale:.2f}
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.12 0.42 0.16 roughness 0.8 }}
          geometry Cone {{ bottomRadius {0.9*tscale:.2f} height {2.0*tscale:.2f} }}
        }}
      ]
    }}
  ]
  name "pine_tree_{i}"
}}""")
    trees_str = "\n".join(trees_list)

    # 8. F1 Sponsor Billboards (12 billboards around circuit)
    billboard_list = []
    sponsors = [
        ("RED BULL RACING", "0.05 0.12 0.35"),
        ("PIRELLI MOTORSPORT", "0.85 0.75 0.05"),
        ("ROLEX TIMEKEEPER", "0.08 0.35 0.18"),
        ("MOBIL 1 FORMULA", "0.85 0.08 0.08"),
        ("SPIELBERG GRAND PRIX", "0.15 0.15 0.20"),
        ("TAG HEUER RACING", "0.85 0.08 0.08"),
    ]
    bb_indices = np.linspace(25, N - 30, 12, dtype=int)
    for k, idx in enumerate(bb_indices):
        title, col_str = sponsors[k % len(sponsors)]
        bb_pos = res_out[idx] + 2.2 * normals[idx]
        bb_heading = np.arctan2(tangents[idx, 1], tangents[idx, 0])
        billboard_list.append(f"""DEF BILLBOARD_{k} Solid {{
  translation {bb_pos[0]:.4f} {bb_pos[1]:.4f} 1.6
  rotation 0 0 1 {bb_heading:.4f}
  children [
    # Support Poles
    Pose {{
      translation -4 0 -0.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.2 0.2 0.25 metalness 0.9 }}
          geometry Cylinder {{ height 1.8 radius 0.08 }}
        }}
      ]
    }}
    Pose {{
      translation 4 0 -0.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.2 0.2 0.25 metalness 0.9 }}
          geometry Cylinder {{ height 1.8 radius 0.08 }}
        }}
      ]
    }}
    # Sponsor Board Banner
    Pose {{
      translation 0 0 0.5
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor {col_str} roughness 0.2 }}
          geometry Box {{ size 9.0 0.12 1.8 }}
        }}
      ]
    }}
  ]
  name "billboard_{k}"
}}""")
    billboards_str = "\n".join(billboard_list)

    # 9. Braking Distance Markers before Turn 1 (150m, 100m, 50m)
    dist_markers_list = []
    # Start straight goes towards Turn 1 at idx ~ 100
    for d_idx, dist_val in [(65, "150"), (75, "100"), (85, "50")]:
        dm_pos = res_out[d_idx] + 1.2 * normals[d_idx]
        dm_heading = np.arctan2(tangents[d_idx, 1], tangents[d_idx, 0])
        dist_markers_list.append(f"""DEF DIST_MARKER_{dist_val} Solid {{
  translation {dm_pos[0]:.4f} {dm_pos[1]:.4f} 0.6
  rotation 0 0 1 {dm_heading:.4f}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.95 0.95 0.95 roughness 0.2 }}
      geometry Box {{ size 0.10 1.0 1.2 }}
    }}
  ]
  name "dist_marker_{dist_val}"
}}""")
    dist_markers_str = "\n".join(dist_markers_list)

    # 10. Start / Finish Line & Gantry (Scaled for track width)
    post_y = half_w + wall_thickness + 0.8
    gantry_w = 2.0 * post_y + 0.6
    start_gantry_str = f"""DEF START_GANTRY Solid {{
  translation {start_pos[0]:.4f} {start_pos[1]:.4f} 0.0
  rotation 0 0 1 {start_heading:.4f}
  children [
    # Left Pillar
    Pose {{
      translation 0 {post_y:.2f} 2.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.12 0.12 0.16 metalness 0.8 }}
          geometry Cylinder {{ height 5.6 radius 0.15 }}
        }}
      ]
    }}
    # Right Pillar
    Pose {{
      translation 0 -{post_y:.2f} 2.8
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.12 0.12 0.16 metalness 0.8 }}
          geometry Cylinder {{ height 5.6 radius 0.15 }}
        }}
      ]
    }}
    # Overhead Truss Arch
    Pose {{
      translation 0 0 5.6
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.06 0.14 0.35 metalness 0.6 roughness 0.2 }}
          geometry Box {{ size 0.6 {gantry_w:.2f} 0.8 }}
        }}
      ]
    }}
    # Start Lights (5 Red F1 Start Gantry Lights)
    Pose {{
      translation 0.32 -1.6 5.6
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.8 0.0 0.0 }}
          geometry Cylinder {{ height 0.15 radius 0.18 }}
        }}
      ]
    }}
    Pose {{
      translation 0.32 -0.8 5.6
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.8 0.0 0.0 }}
          geometry Cylinder {{ height 0.15 radius 0.18 }}
        }}
      ]
    }}
    Pose {{
      translation 0.32 0.0 5.6
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.8 0.0 0.0 }}
          geometry Cylinder {{ height 0.15 radius 0.18 }}
        }}
      ]
    }}
    Pose {{
      translation 0.32 0.8 5.6
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.8 0.0 0.0 }}
          geometry Cylinder {{ height 0.15 radius 0.18 }}
        }}
      ]
    }}
    Pose {{
      translation 0.32 1.6 5.6
      children [
        Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.05 0.05 emissiveColor 0.8 0.0 0.0 }}
          geometry Cylinder {{ height 0.15 radius 0.18 }}
        }}
      ]
    }}
  ]
  name "start_gantry"
}}"""

    # Assemble World
    wbt_content = f"""#VRML_SIM R2025a utf8
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/bmw/BmwX5.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/devices/velodyne/protos/VelodynePuck.proto"
EXTERNPROTO "../protos/Astra.proto"

WorldInfo {{
  info [
    "Red Bull Ring (Spielberg) Grand Prix Circuit - Webots 3D",
    "Formula 1 Autonomous Racing Simulation with BMW X5",
    "Track Width: {track_width:.1f}m | Lap Length: ~1030m | Wall Height: 2.0m"
  ]
  title "Red Bull Ring F1 Grand Prix - BMW X5 Simulation"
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
  position {start_pos[0]:.2f} {start_pos[1]:.2f} 35.0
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
  ambientIntensity 0.4
  direction 0.6 0.3 -0.85
  intensity 1.4
  castShadows TRUE
}}
DEF GROUND Solid {{
  translation 0 0 -0.2000
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.20 0.48 0.18
        roughness 0.95
        metalness 0.0
      }}
      geometry Plane {{
        size 550 450
      }}
    }}
  ]
  boundingObject Plane {{
    size 550 450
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
      }}
    }}
  ]
  contactMaterial "barrier"
{in_wall_bo_str}
  name "inner_barrier"
}}
DEF START_FINISH_LINE Solid {{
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
}}
{start_gantry_str}
{grandstand_str}
{pit_building_str}
{billboards_str}
{dist_markers_str}
{trees_str}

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
    print(f"Successfully generated Red Bull Ring world: {output_path}")

if __name__ == "__main__":
    track_w = 9.0
    png_path = "/home/amir/F1-10/maps/redbull_ring.png"
    out_wbt = "/home/amir/F1-10/worlds/redbull_ring.wbt"
    print(f"Generating enhanced Red Bull Ring F1 World ({track_w}m track) with BMW X5 and Grand Prix Scenery...")
    res_in, res_out, centerline, tangents, normals, curvatures = generate_track_geometry(png_path, track_width=track_w)
    build_wbt_world(res_in, res_out, centerline, tangents, normals, curvatures, out_wbt, track_width=track_w)
