#!/usr/bin/env python3
"""
Verification of Deterministic FSM Behavior & State Transitions
Directly verifies the production controller algorithms from controllers/f1tenth_controller/f1tenth_controller.py
"""

import sys
import os
import math

# Add controller path
CONTROLLER_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "../controllers/f1tenth_controller"))
if CONTROLLER_DIR not in sys.path:
    sys.path.insert(0, CONTROLLER_DIR)

from f1tenth_controller import (
    STATE_INIT,
    STATE_STRAIGHT_BLAST,
    STATE_CORNER_APPROACH,
    STATE_CORNERING_APEX,
    STATE_WALL_AVOIDANCE_CRITICAL,
    STATE_STUCK_RECOVERY,
    MAX_LIDAR_RANGE,
    R_BUBBLE,
    sanitize_and_process_lidar,
    compute_smooth_steering,
    transition_fsm,
    verify_fsm_behavior
)

def run_extended_verification():
    print("=" * 80)
    print("[EXTENDED-TEST] RUNNING EDGE-CASE & HYSTERESIS INTEGRITY CHECKS...")

    # 1. Apex Exit Hysteresis (Prevent 1-tick chatter between APEX and STRAIGHT_BLAST)
    # When front_dist is 14.0m (between 13.0m and 18.0m) and steer is small,
    # entering STRAIGHT_BLAST would immediately violate its 15.0m exit threshold.
    # It must route through CORNER_APPROACH until front_dist > 18.0m.
    s_apex_mid = transition_fsm(
        current_state=STATE_CORNERING_APEX,
        front_dist=14.0,
        min_side_dist=4.5,
        min_bubble_dist=4.5,
        ttc=2.0,
        current_speed_kmh=26.0,
        steer_rad=0.04,
        sensors_ok=True,
        reverse_ticks=0,
        stall_ticks=0
    )
    assert s_apex_mid == STATE_CORNER_APPROACH, f"Apex mid-exit chatter failed: got {s_apex_mid}"
    print("  [PASS] Extended 1: Apex exit at 14.0m routes via CORNER_APPROACH (prevents 1-tick oscillation)")

    # When front_dist > 18.0m and steer is aligned (< 0.12 rad), direct entry to STRAIGHT_BLAST is allowed:
    s_apex_wide = transition_fsm(
        current_state=STATE_CORNERING_APEX,
        front_dist=22.0,
        min_side_dist=5.0,
        min_bubble_dist=5.0,
        ttc=3.0,
        current_speed_kmh=26.0,
        steer_rad=0.03,
        sensors_ok=True,
        reverse_ticks=0,
        stall_ticks=0
    )
    assert s_apex_wide == STATE_STRAIGHT_BLAST, f"Apex wide-exit failed: got {s_apex_wide}"
    print("  [PASS] Extended 2: Apex exit at 22.0m cleanly enters STRAIGHT_BLAST")

    # 2. Re-entry to STRAIGHT_BLAST from CORNER_APPROACH requires abs(steer) < 0.12 rad
    s_approach_turning = transition_fsm(
        current_state=STATE_CORNER_APPROACH,
        front_dist=20.0, # > 18.0m
        min_side_dist=4.0,
        min_bubble_dist=4.0,
        ttc=2.5,
        current_speed_kmh=38.0,
        steer_rad=0.18, # > 0.12 rad (still steering hard!)
        sensors_ok=True,
        reverse_ticks=0,
        stall_ticks=0
    )
    assert s_approach_turning == STATE_CORNER_APPROACH, f"Approach steer guard failed: got {s_approach_turning}"
    print("  [PASS] Extended 3: STRAIGHT_BLAST entry blocked when |steer| >= 0.12 rad despite front > 18m")

    # 3. Stuck Recovery Preemption and Terminating Transition
    # When in STUCK_RECOVERY, vehicle must NOT self-preempt even if stall_ticks > 40
    s_stuck_progress = transition_fsm(
        current_state=STATE_STUCK_RECOVERY,
        front_dist=2.5,
        min_side_dist=2.0,
        min_bubble_dist=2.0,
        ttc=1.0,
        current_speed_kmh=-12.0,
        steer_rad=0.0,
        sensors_ok=True,
        reverse_ticks=20, # < 35
        stall_ticks=45    # sustained stall counter
    )
    assert s_stuck_progress == STATE_STUCK_RECOVERY, f"Stuck progress failed: got {s_stuck_progress}"

    s_stuck_exit = transition_fsm(
        current_state=STATE_STUCK_RECOVERY,
        front_dist=4.5,   # > 4.0m
        min_side_dist=3.0,
        min_bubble_dist=3.0,
        ttc=2.0,
        current_speed_kmh=-12.0,
        steer_rad=0.0,
        sensors_ok=True,
        reverse_ticks=35, # >= 35 ticks
        stall_ticks=45    # old stall counter should not block exit
    )
    assert s_stuck_exit == STATE_CORNER_APPROACH, f"Stuck exit failed: got {s_stuck_exit}"
    print("  [PASS] Extended 4: STUCK_RECOVERY progress & completion deadlock-free (no self-preemption)")

    # 4. LiDAR Sanitization Verification
    raw_sample = [float("nan"), float("inf"), -1.0, 0.0, 0.04, 0.05, 0.06, 12.5, 30.5, None]
    clean_sample = sanitize_and_process_lidar(raw_sample, max_range=30.0)
    expected_sample = [30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 0.06, 12.5, 30.0, 30.0]
    assert clean_sample == expected_sample, f"LiDAR sanitization failed: {clean_sample} != {expected_sample}"
    print("  [PASS] Extended 5: LiDAR Sanitization correctly clamps NaN/inf/<=0.05m/>30.0m to MAX_LIDAR_RANGE")

    print("[EXTENDED-TEST] ALL EXTENDED INTEGRITY ASSERTIONS PASSED!")
    print("=" * 80)

if __name__ == "__main__":
    verify_fsm_behavior()
    run_extended_verification()
