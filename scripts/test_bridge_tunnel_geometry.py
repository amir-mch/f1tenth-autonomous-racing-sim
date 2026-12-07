import numpy as np
from scipy.interpolate import splprep, splev
import scipy.signal

def generate_track_spine(n_samples=1200):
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
        [215.0, 175.0],    # Turn 4: SHARP HAIRPIN 1 Entry (acute)
        [185.0, 152.0],    # Hairpin 1 Apex (acute R~15m)
        [182.0, 125.0],    # Hairpin 1 Exit
        [155.0, 102.0],    # Turn 5: SHARP CHICANE Left (R~15m)
        [125.0, 115.0],    # Turn 6: SHARP CHICANE Right (R~15m)
        [95.0, 150.0],     # Chicane Exit -> BRIDGE INCLINE START
        [65.0, 195.0],     # Bridge Ramp Incline (Z: 0.05 -> 7.0m)
        [25.0, 240.0],     # Bridge Deck Start (Z = 7.0m)
        [-25.0, 270.0],    # Bridge Center Span (Z = 7.0m)
        [-75.0, 280.0],    # Bridge Deck Plateau (Z = 7.0m)
        [-125.0, 270.0],   # Bridge Ramp Decline (Z: 7.0 -> 0.05m)
        [-170.0, 240.0],   # Bridge Ramp Exit -> SHARP TURN
        [-205.0, 205.0],   # Turn 8: SHARP 90-DEGREE CORNER (R~16m)
        [-225.0, 160.0],   # Sector 3 High Speed Straight -> TUNNEL APPROACH
        [-225.0, 105.0],   # TUNNEL ENTRANCE PORTAL (Start of Enclosed Tunnel, Z=0.05)
        [-212.0, 45.0],    # TUNNEL CURVED MIDPOINT (Gentle curve inside tunnel)
        [-185.0, -15.0],   # TUNNEL EXIT PORTAL (End of Enclosed Tunnel)
        [-150.0, -60.0],   # Braking Zone after Tunnel
        [-115.0, -75.0],   # Turn 11: SHARP HAIRPIN 2 Entry
        [-80.0, -55.0],    # Hairpin 2 Apex (acute R~15m)
        [-75.0, -20.0],    # Hairpin 2 Exit
        [-70.0, 8.0]       # Final smooth merge into Main Straight [-60, 0]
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

    # Elevation profile Z(s):
    # Sector 2 Bridge: indices 460 to 710
    # Incline ramp: 460 to 530 (Z: 0.05 -> 7.00m)
    # Bridge deck: 530 to 640 (Z = 7.00m)
    # Decline ramp: 640 to 710 (Z: 7.00 -> 0.05m)
    z_elev = np.full(n_samples, 0.050)
    b_start, b_top1, b_top2, b_end = 460, 530, 640, 710
    for i in range(b_start, b_top1):
        t = (i - b_start) / float(b_top1 - b_start)
        z_elev[i] = 0.050 + 6.950 * (0.5 - 0.5 * np.cos(np.pi * t))
    for i in range(b_top1, b_top2):
        z_elev[i] = 7.000
    for i in range(b_top2, b_end):
        t = (i - b_top2) / float(b_end - b_top2)
        z_elev[i] = 0.050 + 6.950 * (0.5 + 0.5 * np.cos(np.pi * t))

    # Tunnel sector: indices 840 to 960 (length 150m, Z = 0.05m ground)
    t_start, t_end = 840, 960

    return np.column_stack([x_res, y_res]), tangents_res, left_normals, curvatures, z_elev, total_len, (b_start, b_top1, b_top2, b_end), (t_start, t_end)

if __name__ == '__main__':
    centerline, tangents, left_normals, curvatures, z_elev, total_len, bridge_idx, tunnel_idx = generate_track_spine(1200)
    print(f"Total track length: {total_len:.1f} m")
    print(f"Bridge indices: {bridge_idx}, max height: {np.max(z_elev):.2f} m")
    print(f"Tunnel indices: {tunnel_idx}, road height: {z_elev[tunnel_idx[0]]:.2f} m")
    radii = 1.0 / np.maximum(np.abs(curvatures), 1e-6)
    min_i = np.argmin(radii)
    print(f"Sharpest corner radius: {radii[min_i]:.1f} m at index {min_i} pos ({centerline[min_i, 0]:.1f}, {centerline[min_i, 1]:.1f})")
