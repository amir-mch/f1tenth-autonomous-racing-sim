#!/usr/bin/env python3
"""
Verification suite for F1TENTH speed calibration, Mobile Web Teleop + SLAM server,
and SLAM Toolbox YAML configurations.
"""

import os
import sys
import tempfile
import time
import yaml
from pathlib import Path
from fastapi.testclient import TestClient

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "controllers" / "f1tenth_controller"))

import f1tenth_controller as fc
import web_teleop_slam as wts


def test_f1tenth_speed_and_steer_limits():
    assert abs(fc.MAX_SPEED_MPS - 30.0) < 1e-6, f"Expected MAX_SPEED_MPS=30.0, got {fc.MAX_SPEED_MPS}"
    assert abs(fc.MIN_SPEED_MPS - (-10.0)) < 1e-6, f"Expected MIN_SPEED_MPS=-10.0, got {fc.MIN_SPEED_MPS}"
    assert abs(fc.MAX_STEER_RAD - 0.4189) < 1e-4, f"Expected MAX_STEER_RAD=0.4189, got {fc.MAX_STEER_RAD}"
    assert not hasattr(fc, "compute_vehicle_gear"), "Multi-speed gear shifting should be removed"
    print("  [PASS] F1TENTH speed (30 m/s), steer (0.4189 rad), and single-gear drive verified.")


def test_slam_yaml_configs():
    cfg_2d = yaml.safe_load((ROOT / "configs" / "slam_2d_params.yaml").read_text())
    p2 = cfg_2d["slam_toolbox"]["ros__parameters"]
    assert p2["odom_frame"] == "odom"
    assert p2["map_frame"] == "map"
    assert p2["base_frame"] == "ego_racecar/base_link"
    assert p2["scan_topic"] == "/scan"
    assert p2["mode"] == "mapping"

    cfg_3d = yaml.safe_load((ROOT / "configs" / "slam_3d_params.yaml").read_text())
    p3 = cfg_3d["slam_toolbox"]["ros__parameters"]
    assert p3["odom_frame"] == "odom"
    assert p3["map_frame"] == "map"
    assert p3["base_frame"] == "bmw_x3/base_link"
    assert p3["scan_topic"] == "/scan"
    assert p3["mode"] == "mapping"
    print("  [PASS] SLAM 2D & 3D YAML configs verified.")


def test_web_teleop_and_map_endpoints():
    state = wts.TeleopSlamState()
    app = wts.create_app(state)
    client = TestClient(app)

    # 1. HTML UI
    r = client.get("/")
    assert r.status_code == 200
    assert "F1TENTH Racing Pad" in r.text
    assert "/ws" in r.text
    assert "api/map.png" not in r.text

    # 1b. LAN IP discovery excludes VPN & Docker
    lan_ips = wts.get_lan_ips()
    assert "10.66.0.24" not in lan_ips, f"VPN IP leaked into LAN IPs: {lan_ips}"

    # 2. Status endpoint
    r = client.get("/api/status")
    assert r.status_code == 200
    assert r.json()["max_speed_mps"] == wts.DEFAULT_MAX_SPEED_MPS

    # 3. Map placeholder when no /map received yet
    r = client.get("/api/map.png")
    assert r.status_code == 200
    assert r.headers["content-type"] == "image/png"

    # 4. Save map before /map arrives -> 400
    r = client.post("/api/save_map", json={"name": "test_empty"})
    assert r.status_code == 400

    # 5. WebSocket drive command clamping + deadman stop on disconnect
    with client.websocket_connect("/ws") as ws:
        ws.send_json({"throttle": 1.0, "steer": 1.0, "max_speed": 25.0})
        snap = ws.receive_json()
        assert abs(snap["target_speed_mps"] - wts.F1TENTH_MAX_SPEED_MPS) < 1e-5
        assert abs(snap["target_steer_rad"] - wts.F1TENTH_MAX_STEER_RAD) < 1e-5
        assert snap["cmd_alive"] is True

    # After disconnect with 0 active clients, state must immediately stop
    snap_after = state.snapshot()
    assert snap_after["target_speed_mps"] == 0.0
    assert snap_after["target_steer_rad"] == 0.0
    assert snap_after["active_clients"] == 0

    # 6. Deadman timeout check
    state.set_drive(1.0, -0.5, 4.0)
    assert state.snapshot()["cmd_alive"] is True
    with state.lock:
        state.last_cmd_time = time.time() - (wts.DEADMAN_TIMEOUT_SEC + 0.2)
    snap_timeout = state.snapshot()
    assert snap_timeout["cmd_alive"] is False
    assert snap_timeout["target_speed_mps"] == 0.0
    assert snap_timeout["target_steer_rad"] == 0.0

    # 7. Map rendering & saving (.pgm + .yaml)
    grid = [0, 0, 100, -1]
    png = wts.render_occupancy_grid_png(grid, 2, 2, 0.05, -1.0, -1.0, robot_pose=(-0.95, -0.95, 0.0))
    assert png.startswith(b"\x89PNG")

    with tempfile.TemporaryDirectory() as tmpdir:
        pgm_path, yaml_path = wts.save_occupancy_grid_files(
            grid, 2, 2, 0.05, -1.0, -1.0, tmpdir, "unit_test_map"
        )
        assert os.path.exists(pgm_path)
        assert os.path.exists(yaml_path)
        meta = yaml.safe_load(Path(yaml_path).read_text())
        assert meta["image"] == "unit_test_map.pgm"
        assert abs(meta["resolution"] - 0.05) < 1e-6

    print("  [PASS] Web Teleop HTTP, WebSocket clamping, deadman stop, and SLAM map save verified.")


if __name__ == "__main__":
    print("=" * 70)
    print("RUNNING F1TENTH SPEED, WEB TELEOP & SLAM VERIFICATION")
    print("=" * 70)
    test_f1tenth_speed_and_steer_limits()
    test_slam_yaml_configs()
    test_web_teleop_and_map_endpoints()
    print("=" * 70)
    print("ALL WEB TELEOP & SLAM TESTS PASSED!")
    print("=" * 70)
