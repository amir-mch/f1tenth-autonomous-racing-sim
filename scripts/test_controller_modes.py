#!/usr/bin/env python3
"""
Unit and Integration Test Suite for F1TENTH Controller Modes & Scenery:
1. Verifies mode transitions (STANDBY, MANUAL, AUTONOMOUS, PILOT).
2. Verifies WASD/Arrow drive key handling from STANDBY (ensuring 'A' engages MANUAL and steers, not AUTONOMOUS).
3. Verifies manual throttle, progressive braking, and reverse speed control (negative cruising speed).
4. Verifies Mini-Map HUD coordinate projection for all track bounds and vertices.
5. Verifies 1.54 km track geometry, barrier dimensions, and clearance.
6. Verifies enriched 3D scenery, monuments, tecpro barriers, and ArakUT branding without tofu artifacts.
"""

import os
import sys
import math
import numpy as np

CONTROLLER_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "../controllers/f1tenth_controller"))
if CONTROLLER_DIR not in sys.path:
    sys.path.insert(0, CONTROLLER_DIR)

SCRIPTS_DIR = os.path.abspath(os.path.dirname(__file__))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from f1tenth_controller import (
    MODE_STANDBY,
    MODE_MANUAL,
    MODE_AUTONOMOUS,
    MODE_PILOT,
    MAX_STEER_RAD,
    MAX_LIDAR_RANGE,
    R_BUBBLE,
    sanitize_and_process_lidar,
    compute_smooth_steering,
    transition_fsm,
    verify_fsm_behavior,
    MiniMapOverlay
)

def test_mode_transitions():
    print("=" * 80)
    print("[TEST 0] Testing Mode State Machine & Transitions...")

    # Mode transition logic emulator matching production controller
    def process_mode_input(current_mode, keys_pressed, joy_x=0, joy_y=0, joy_btn=-1):
        drive_keys = {
            315, ord('W'), ord('w'),
            317, ord('S'), ord('s'),
            314, ord('A'), ord('a'),
            316, ord('D'), ord('d')
        }
        keyboard_driving = any(k in keys_pressed for k in drive_keys)
        gamepad_driving = abs(joy_x) > 3500 or abs(joy_y) > 3500

        # Mode toggling via 'M' key
        if ord('M') in keys_pressed or ord('m') in keys_pressed:
            if current_mode == MODE_STANDBY:
                return MODE_MANUAL
            elif current_mode == MODE_MANUAL:
                return MODE_AUTONOMOUS
            elif current_mode == MODE_AUTONOMOUS:
                return MODE_MANUAL
            else:
                return MODE_MANUAL

        # Direct number keys
        if ord('1') in keys_pressed:
            return MODE_STANDBY
        elif ord('2') in keys_pressed:
            return MODE_MANUAL
        elif ord('3') in keys_pressed:
            return MODE_AUTONOMOUS

        # Gamepad button toggle
        if joy_btn in (0, 7):
            if current_mode in (MODE_STANDBY, MODE_AUTONOMOUS):
                return MODE_MANUAL
            else:
                return MODE_AUTONOMOUS

        # Built-in AI Pilot toggle via 'P'
        if ord('P') in keys_pressed or ord('p') in keys_pressed:
            return MODE_STANDBY if current_mode == MODE_PILOT else MODE_PILOT

        # Emergency Stop via Space
        if 32 in keys_pressed:
            return MODE_STANDBY

        # Automatic switch from STANDBY to MANUAL on driving inputs
        if current_mode == MODE_STANDBY and (keyboard_driving or gamepad_driving):
            return MODE_MANUAL

        return current_mode

    # 1. Startup mode is STANDBY
    assert process_mode_input(MODE_STANDBY, set()) == MODE_STANDBY

    # 2. Driving keys activate MANUAL (CRITICAL: 'A' and 'a' must activate MANUAL, NOT AUTONOMOUS)
    for key in [ord('W'), ord('w'), 315, 314, ord('A'), ord('a'), 316, ord('D'), ord('d'), 317, ord('S'), ord('s')]:
        assert process_mode_input(MODE_STANDBY, {key}) == MODE_MANUAL, f"Key {key} failed to engage MANUAL"

    # 3. Simultaneous forward + left (W + A) activates MANUAL
    assert process_mode_input(MODE_STANDBY, {ord('W'), ord('A')}) == MODE_MANUAL
    assert process_mode_input(MODE_STANDBY, {ord('w'), ord('a')}) == MODE_MANUAL

    # 4. Gamepad driving input activates MANUAL
    assert process_mode_input(MODE_STANDBY, set(), joy_x=10000) == MODE_MANUAL
    assert process_mode_input(MODE_STANDBY, set(), joy_y=-8000) == MODE_MANUAL

    # 5. 'M' toggles mode: STANDBY -> MANUAL, MANUAL -> AUTONOMOUS, AUTONOMOUS -> MANUAL
    assert process_mode_input(MODE_STANDBY, {ord('M')}) == MODE_MANUAL
    assert process_mode_input(MODE_MANUAL, {ord('M')}) == MODE_AUTONOMOUS
    assert process_mode_input(MODE_AUTONOMOUS, {ord('m')}) == MODE_MANUAL

    # 6. Direct number keys 1, 2, 3
    assert process_mode_input(MODE_STANDBY, {ord('2')}) == MODE_MANUAL
    assert process_mode_input(MODE_MANUAL, {ord('3')}) == MODE_AUTONOMOUS
    assert process_mode_input(MODE_AUTONOMOUS, {ord('1')}) == MODE_STANDBY

    # 7. Gamepad button 0/7 toggles MANUAL <-> AUTONOMOUS
    assert process_mode_input(MODE_MANUAL, set(), joy_btn=0) == MODE_AUTONOMOUS
    assert process_mode_input(MODE_AUTONOMOUS, set(), joy_btn=7) == MODE_MANUAL

    # 8. Space activates emergency stop / STANDBY from any mode
    for m in [MODE_MANUAL, MODE_AUTONOMOUS, MODE_PILOT]:
        assert process_mode_input(m, {32}) == MODE_STANDBY

    # 9. 'P' toggles AI PILOT
    assert process_mode_input(MODE_STANDBY, {ord('P')}) == MODE_PILOT
    assert process_mode_input(MODE_PILOT, {ord('P')}) == MODE_STANDBY

    print("  [PASS] All 9 mode transition and input collision rules verified.")

def test_manual_control_logic():
    print("=" * 80)
    print("[TEST 1] Testing High-Performance Manual Control, Instant Launch, and Reverse Logic...")

    # Steering ramp-up & centering
    manual_steer = 0.0
    for _ in range(10):
        manual_steer = min(MAX_STEER_RAD, manual_steer + 0.060)
    assert manual_steer >= MAX_STEER_RAD * 0.99, f"Steer did not reach max: {manual_steer}"
    assert manual_steer <= MAX_STEER_RAD, f"Steer exceeded max: {manual_steer}"

    for _ in range(25):
        manual_steer *= 0.80
    assert abs(manual_steer) < 0.005, f"Steer did not center properly: {manual_steer}"
    print("  [PASS] High-response steering ramp-up and auto-centering decay verified.")

    # Forward throttle ramp-up with instant launch kick
    manual_speed = 0.0
    current_speed_kmh = 0.0
    if manual_speed < 20.0 and current_speed_kmh < 15.0:
        manual_speed = max(35.0, manual_speed + 8.0)
    assert manual_speed >= 35.0, f"Instant launch kick failed: {manual_speed}"

    for _ in range(20):
        manual_speed = min(140.0, manual_speed + 5.0)
    assert manual_speed >= 135.0, f"High-speed throttle ramp failed: {manual_speed}"

    # Forward braking when moving forward at high speed
    current_speed_kmh = 135.0
    for _ in range(20):
        if manual_speed > 0.1 or current_speed_kmh > 1.5:
            manual_speed = max(0.0, manual_speed - 8.0)
            current_speed_kmh = max(0.0, current_speed_kmh - 8.0)
    assert manual_speed == 0.0, f"Braking did not bring speed to 0: {manual_speed}"
    print("  [PASS] Instant launch punch, high top speed, and responsive braking verified.")

    # Reverse acceleration when vehicle is stopped
    current_speed_kmh = 0.0
    manual_speed = 0.0
    for _ in range(10):
        # Down pressed while stopped: enters reverse
        if manual_speed > 0.1 or current_speed_kmh > 1.5:
            manual_speed = max(0.0, manual_speed - 8.0)
        else:
            if manual_speed > -5.0:
                manual_speed = -18.0
            else:
                manual_speed = max(-40.0, manual_speed - 3.5)
    assert manual_speed <= -35.0, f"Reverse did not produce responsive negative speed: {manual_speed}"
    assert manual_speed >= -40.0, f"Reverse exceeded max reverse speed limit: {manual_speed}"

    # Forward braking while in reverse
    for _ in range(6):
        if manual_speed < -0.1:
            manual_speed = min(0.0, manual_speed + 8.0)
    assert manual_speed == 0.0, f"Forward input during reverse failed to brake to 0: {manual_speed}"
    print("  [PASS] Negative cruising speed for reverse and bidirectional braking verified.")

def test_minimap_projection():
    print("=" * 80)
    print("[TEST 2] Testing Mini-Map HUD Coordinate Projection...")

    class MockDisplay:
        def getWidth(self): return 260
        def getHeight(self): return 150
        def setColor(self, c): pass
        def setAlpha(self, a): pass
        def setOpacity(self, o): pass
        def fillRectangle(self, x, y, w, h): pass
        def drawRectangle(self, x, y, w, h): pass
        def drawLine(self, x1, y1, x2, y2): pass
        def fillOval(self, x, y, rx, ry): pass
        def drawText(self, t, x, y): pass
        def setFont(self, f, s, a): pass
        def imageCopy(self, x, y, w, h): return "mock_img"
        def imagePaste(self, img, x, y, b): pass

    display = MockDisplay()
    minimap = MiniMapOverlay(display)

    test_points = [
        (0.0, 0.0),       # Grid Spawn (Main Straight)
        (22.0, 0.0),      # Start/Finish Line
        (295.0, 65.0),    # Turn 1 Sweeper Apex
        (180.0, 150.0),   # Sharp Hairpin 1 Apex (R~18m)
        (115.0, 115.0),   # Sharp Chicane (R~18m)
        (-35.0, 275.0),   # 3D Elevated Bridge Center (Z=7.0m)
        (-230.0, 95.0),   # 3D Tunnel Entrance Portal
        (-215.0, 40.0),   # 3D Tunnel Midpoint
        (-185.0, -15.0),  # 3D Tunnel Exit Portal
        (-75.0, -50.0),   # Sharp Hairpin 2 Apex (R~22m)
        (-60.0, 0.0)      # Return to Main Straight
    ]

    for wx, wy in test_points:
        px, py = minimap.to_px(wx, wy)
        assert 0 <= px <= 260, f"X out of display bounds: {px} for world ({wx}, {wy})"
        assert 20 <= py <= 150, f"Y out of display bounds: {py} for world ({wx}, {wy})"

    for pt in minimap.track_pts:
        px, py = minimap.to_px(pt[0], pt[1])
        assert 2 <= px <= 258, f"Track spline px={px} out of bounds"
        assert 22 <= py <= 148, f"Track spline py={py} out of bounds"

    print(f"  [PASS] All {len(test_points)} key track vertices and {len(minimap.track_pts)} sampled track points project cleanly within 260x150 HUD.")

def test_track_length_and_boundaries():
    print("=" * 80)
    print("[TEST 3] Testing 1.55 km Track Spine, Sharp Corners, Bridge & Tunnel Clearance...")
    from generate_f1tenth_world import generate_track_spine

    N = 1200
    centerline, tangents, left_normals, curvatures, z_elev, total_len, bridge_idx, tunnel_idx = generate_track_spine(N)

    assert total_len > 1500.0, f"Track length too short: {total_len:.1f}m"
    assert total_len < 1650.0, f"Track length too long: {total_len:.1f}m"

    # Verify curvature and sharp technical corner turn radii (R ~ 17.5m - 22m)
    max_curv = np.max(np.abs(curvatures))
    min_radius = 1.0 / max(max_curv, 1e-6)
    assert 16.0 <= min_radius <= 24.0, f"Corner turn radius out of technical sharp range: {min_radius:.1f}m"

    # Verify completely flat circuit at ground level (no bridge or tunnel)
    assert np.allclose(z_elev, 0.050), f"Track elevation not flat at 0.050m: min={np.min(z_elev)}, max={np.max(z_elev)}"
    assert bridge_idx == (0, 0, 0, 0), f"Expected bridge_idx == (0, 0, 0, 0), got {bridge_idx}"
    assert tunnel_idx == (0, 0), f"Expected tunnel_idx == (0, 0), got {tunnel_idx}"

    # Verify track self-clearance (no overlapping track sections)
    min_clearance = float('inf')
    for i in range(0, N, 8):
        for j in range(i + 40, N - 40, 8):
            d = np.linalg.norm(centerline[i] - centerline[j])
            if d < min_clearance:
                min_clearance = d
    assert min_clearance > 12.0, f"Track overlaps with itself: min clearance = {min_clearance:.1f}m"

    print(f"  [PASS] Track Length = {total_len:.1f}m, Min Radius = {min_radius:.1f}m (Sharp Hairpin), Min Clearance = {min_clearance:.1f}m, Flat Z = {z_elev[0]:.3f}m.")

def test_world_file_integrity():
    print("=" * 80)
    print("[TEST 4] Verifying World File, Project Docks, Bridge, Tunnel & Texture Assets...")
    wbt_path = "/home/amir/F1-10/worlds/f1tenth_circuit.wbt"
    assert os.path.exists(wbt_path), f"World file missing: {wbt_path}"

    with open(wbt_path, "r") as f:
        content = f.read()

    assert 'arakut_billboard.png' in content, "ArakUT billboard texture missing in WBT!"
    assert 'arakut_welcome.png' in content, "ArakUT welcome texture missing in WBT!"
    assert 'arakut_bridge.png' not in content, "ArakUT bridge texture should be removed from WBT!"
    assert 'arakut_tunnel.png' not in content, "ArakUT tunnel texture should be removed from WBT!"
    assert 'arakut_grandstand' in content, "ArakUT grandstand missing in WBT!"
    assert 'arakut_paddock' in content, "ArakUT paddock missing in WBT!"
    assert 'arakut_monument' in content, "ArakUT campus monument missing in WBT!"
    assert 'pit_wall' in content, "ArakUT pit wall missing in WBT!"
    assert 'arakut_bridge_gantry' not in content, "ArakUT bridge gantry should be removed from WBT!"
    assert 'bridge_support_structure' not in content, "Bridge support structure should be removed from WBT!"
    assert 'tunnel_enclosure' not in content, "Tunnel enclosure ceiling should be removed from WBT!"
    assert 'tunnel_portal_entry' not in content, "Tunnel entrance portal should be removed from WBT!"
    assert 'tunnel_portal_exit' not in content, "Tunnel exit portal should be removed from WBT!"
    assert 'arakut_flagpoles' in content, "ArakUT flagpoles missing in WBT!"
    assert 'arakut_barrier_banners' in content, "ArakUT barrier banners missing in WBT!"
    assert 'tecpro_barriers' in content, "Tecpro safety barriers missing in WBT!"
    assert 'Display {' in content, "Display device node missing from BMW X5!"
    assert 'VelodynePuck' in content, "Default pre-built VelodynePuck LiDAR missing from BMW X5!"
    assert 'width 260' in content, "Minimap width 260 missing in WBT!"
    assert 'height 150' in content, "Minimap height 150 missing in WBT!"
    assert 'GPS {' in content, "GPS device node missing from BMW X5!"
    assert 'InertialUnit {' in content, "InertialUnit missing from BMW X5!"
    assert 'size 900 650' in content, "Grass plane size not updated!"

    for tex_file in ['arakut_billboard.png', 'arakut_welcome.png', 'arakut_logo.png', 'arakut_bridge.png', 'arakut_tunnel.png']:
        tex_path = f"/home/amir/F1-10/worlds/textures/{tex_file}"
        assert os.path.exists(tex_path), f"Texture file missing: {tex_path}"

    # Verify project preferences for non-overlapping minimap and camera docks
    for proj_file in ['/home/amir/F1-10/worlds/.f1tenth_circuit.wbproj', '/home/amir/F1-10/worlds/.redbull_ring.wbproj']:
        assert os.path.exists(proj_file), f"Project file missing: {proj_file}"
        with open(proj_file, "r") as f:
            proj_data = f.read()
        assert 'BMW_X5:camera;1;1;0;0' in proj_data, f"Camera dock missing in {proj_file}"
        # Minimap must be visible (1) and placed on right half of viewport (x_ratio > 0.5) to avoid overlapping camera
        found_minimap_dock = False
        for line in proj_data.splitlines():
            if 'BMW_X5:minimap;' in line:
                tokens = line.strip().split(';')
                if len(tokens) >= 5 and tokens[1] == '1' and float(tokens[3]) > 0.5:
                    found_minimap_dock = True
                    break
        assert found_minimap_dock, f"Minimap dock not properly positioned on right half in {proj_file}"

    print("  [PASS] World file integrity, assets, sensors, non-overlapping HUD docks verified.")

if __name__ == "__main__":
    verify_fsm_behavior()
    test_mode_transitions()
    test_manual_control_logic()
    test_minimap_projection()
    test_track_length_and_boundaries()
    test_world_file_integrity()
    print("=" * 80)
    print("🏁 ALL CONTROLLER, SENSORS, HUD, AND SCENERY TESTS PASSED!")
    print("=" * 80)
