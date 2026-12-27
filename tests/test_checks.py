"""Verdict checks: replay, recording completeness, sensor calibration, stream accounting, flight judge, world gen."""

import importlib.util
import json
import math
import re
import sys
import unittest
from importlib.machinery import SourceFileLoader
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import check_recording  # noqa: E402
import check_replay  # noqa: E402
from worlds import generate  # noqa: E402

sys.path.insert(0, str(ROOT / "tests"))
import flight_smoke  # noqa: E402
import mission_eval  # noqa: E402
import motion_quality  # noqa: E402

loader = SourceFileLoader("launcher", str(ROOT / "ironlark"))
launcher = importlib.util.module_from_spec(importlib.util.spec_from_loader("launcher", loader))
loader.exec_module(launcher)


def bag(**extra):
    topics = {topic: [f"{topic}-{i}".encode() for i in range(2)] for topic in check_replay.TOPICS}
    topics.update(extra)
    return topics


class Replay(unittest.TestCase):
    def test_identical_bags_pass(self):
        self.assertTrue(check_replay.compare(bag(), bag())["passed"])

    def test_a_topic_missing_from_both_bags_fails(self):
        original, replayed = bag(), bag()
        del original["/lidar/points"], replayed["/lidar/points"]
        report = check_replay.compare(original, replayed)
        self.assertFalse(report["passed"])
        self.assertEqual(report["topics"]["/lidar/points"], {"recorded": 0, "replayed": 0, "equal": False})

    def test_a_message_lost_in_the_replay_fails_where_it_was_lost(self):
        report = check_replay.compare(bag(), bag(**{"/imu/data": [b"/imu/data-0"]}))
        self.assertFalse(report["passed"])
        self.assertEqual(report["topics"]["/imu/data"]["first_difference"], 1)

    def test_a_changed_payload_fails_although_the_count_matches(self):
        report = check_replay.compare(bag(), bag(**{"/camera/image_raw": [b"/camera/image_raw-0", b"other"]}))
        self.assertFalse(report["passed"])
        self.assertEqual(report["topics"]["/camera/image_raw"]["first_difference"], 1)


class Recording(unittest.TestCase):
    PERIODS = check_recording.periods(2, json.loads((ROOT / "config/sensors.json").read_text()))

    def stamps(self, seconds=2.0):
        end = int(seconds * 1e9)
        out = {topic: list(range(period, end + 1, period)) for topic, period in self.PERIODS.items()}
        out["/tf_static"] = [None]
        return out

    def problems(self, stamps, heights=(0.05, 3.0, 0.05)):
        return check_recording.completeness(stamps, self.PERIODS, list(heights))

    def test_periods_come_from_the_rig_and_the_physics_step(self):
        ms = {topic: period // 1_000_000 for topic, period in self.PERIODS.items()}
        self.assertEqual(
            ms,
            {
                "/clock": 2,
                "/imu/data": 4,
                "/ground_truth/pose": 4,
                "/ground_truth/velocity": 4,
                "/lidar/points": 100,
                "/camera/image_raw": 20,
                "/camera/camera_info": 20,
            },
        )

    def test_a_complete_flight_passes(self):
        self.assertEqual(self.problems(self.stamps()), [])

    def test_a_missing_message_is_counted(self):
        stamps = self.stamps()
        del stamps["/imu/data"][100:103]
        self.assertEqual(self.problems(stamps), ["/imu/data: 3 missing and 0 out of order or repeated, at 4 ms"])

    def test_a_repeated_message_fails(self):
        stamps = self.stamps()
        stamps["/camera/image_raw"].insert(5, stamps["/camera/image_raw"][5])
        self.assertIn("/camera/image_raw: 0 missing and 1 out of order or repeated, at 20 ms", self.problems(stamps))

    def test_a_topic_without_messages_fails(self):
        stamps = self.stamps()
        stamps["/tf_static"] = []
        self.assertEqual(self.problems(stamps), ["/tf_static: no messages"])

    def test_a_topic_that_starts_late_or_ends_early_fails(self):
        stamps = self.stamps()
        stamps["/lidar/points"] = stamps["/lidar/points"][2:]
        stamps["/camera/image_raw"] = stamps["/camera/image_raw"][:-2]
        problems = self.problems(stamps)
        self.assertTrue(any(p.startswith("/lidar/points: covers 0.300") for p in problems), problems)
        self.assertTrue(any(p.startswith("/camera/image_raw: covers") for p in problems), problems)

    def test_a_recording_without_the_whole_flight_fails(self):
        for heights in ((0.05, 1.0, 0.05), (3.0, 3.0, 0.05), (0.05, 3.0, 2.0)):
            self.assertEqual(len(self.problems(self.stamps(), heights)), 1, heights)


class Sensors(unittest.TestCase):
    CONFIG = json.loads((ROOT / "config/sensors.json").read_text())

    def at_rest(self, count=2500, gravity=9.81, turning=0.0, tilt=0.0, noise=1.0, up=None):
        import math
        import random

        rng, imu = random.Random(0), self.CONFIG["imu"]
        a, g = imu["accelerometer_noise"] * noise, imu["gyro_noise"] * noise
        angle = math.radians(tilt)
        orientation = (math.sin(angle / 2), 0.0, 0.0, math.cos(angle / 2))
        up = up or (0.0, math.sin(angle), math.cos(angle))
        return [
            (
                tuple(gravity * u + rng.gauss(0, a) for u in up),
                (rng.gauss(0, g), rng.gauss(0, g), turning + rng.gauss(0, g)),
                orientation,
            )
            for _ in range(count)
        ]

    def test_an_imu_at_rest_passes(self):
        self.assertEqual(check_recording.imu_problems(self.at_rest(), self.CONFIG), [])
        self.assertEqual(check_recording.imu_problems(self.at_rest(tilt=1.5), self.CONFIG), [])

    def test_an_imu_that_misreads_rest_fails(self):
        for change, words in (
            ({"gravity": 9.6}, "gravity"),
            ({"turning": 0.01}, "turns"),
            ({"tilt": 5.0}, "tilted"),
            ({"up": (-1.0, 0.0, 0.0)}, "deg from where its orientation puts it"),
            ({"up": (0.0, 0.0, -1.0)}, "180.0 deg from"),
            ({"noise": 3.0}, "spreads 3.0"),
            ({"noise": 0.0}, "spreads 0.00"),
            ({"count": 100}, "fewer than a second"),
        ):
            problems = check_recording.imu_problems(self.at_rest(**change), self.CONFIG)
            self.assertTrue(any(words in p for p in problems), (change, problems))

    def wall(self, scatter):
        import random

        rng = random.Random(1)
        points = [(5.9 + scatter(rng), y / 10, 0.5 + z / 10) for y in range(-10, 10) for z in range(20)]
        distance, angle, residual = check_recording.fit_wall(points)
        return {
            "distance_error_m": abs(distance - 5.9),
            "normal_error_deg": angle,
            "residual_over_noise": residual / self.CONFIG["lidar"]["noise"],
            "camera_points": 400,
            "camera_agreement": 0.99,
            "ground_points": 3000,
            "background_red": 0.0,
        }

    def test_a_wall_seen_with_the_rig_noise_passes(self):
        self.assertEqual(check_recording.wall_problems(self.wall(lambda rng: rng.gauss(0, 0.02))), [])

    def test_returns_scattered_around_the_right_plane_fail(self):
        report = self.wall(lambda rng: rng.uniform(-0.9, 0.9))
        self.assertLess(report["distance_error_m"], 0.05)
        self.assertTrue(any("scatter" in p for p in check_recording.wall_problems(report)))

    def test_a_camera_that_sees_everything_red_fails(self):
        report = self.wall(lambda rng: rng.gauss(0, 0.02)) | {"background_red": 1.0, "camera_agreement": 1.0}
        self.assertEqual(check_recording.wall_problems(report), ["100.0% of the ground in front of the wall looks red"])


class Stream(unittest.TestCase):
    def account(self, **change):
        return {"queued": 1000, "sent": 1000, "acknowledged": 1000, "dropped": 0, "failure": None} | change

    def test_a_stream_that_delivered_everything_passes(self):
        self.assertEqual(launcher.sensing_losses(self.account()), [])

    def test_each_loss_is_named(self):
        self.assertEqual(launcher.sensing_losses(self.account(dropped=3)), ["3 messages dropped on a full queue"])
        self.assertEqual(
            launcher.sensing_losses(self.account(acknowledged=998)), ["the SHM bridge read 998 of 1000 messages"]
        )
        self.assertEqual(
            launcher.sensing_losses(self.account(acknowledged=None)), ["the SHM bridge never acknowledged the stream"]
        )

    def test_a_lost_bridge_names_the_failure_and_what_it_stranded(self):
        failure = "lost the SHM bridge after 990 messages ([Errno 32] Broken pipe)"
        losses = launcher.sensing_losses(self.account(sent=990, acknowledged=None, failure=failure))
        self.assertEqual(losses, [failure, "10 queued messages never sent"])


class Flight(unittest.TestCase):
    def trajectory(self, hover_s=6.0, final=0.017, gap=None, start=0.1):
        out, steps = [], round((10 + 3 + hover_s + 4 + 5) * 10)
        for i in range(steps):
            at = round(start + i / 10, 1)
            phase = at - 10
            height = (
                0.017
                if phase < 0
                else 0.017 + phase * 1.0
                if phase < 3
                else 3.0
                if phase < 3 + hover_s
                else 3.0 - (phase - 3 - hover_s) * 0.75
                if phase < 7 + hover_s
                else final
            )
            if gap is None or not gap[0] <= at < gap[1]:
                out.append({"time": at, "position": [0.01 * phase if phase > 0 else 0.0, 0.0, height]})
        return out

    def judge(self, truth):
        return flight_smoke.judge(truth, truth[-1]["time"] + 0.05)

    def test_a_flight_passes(self):
        result = self.judge(self.trajectory())
        self.assertGreaterEqual(result["hover_s"], 6.0)
        self.assertAlmostEqual(result["peak_height_m"], 3.0)

    def test_landing_underground_fails(self):
        with self.assertRaisesRegex(RuntimeError, "did not physically land: final height -1.00"):
            self.judge(self.trajectory(final=-1.0))

    def test_a_hover_the_drone_did_not_hold_fails(self):
        with self.assertRaisesRegex(RuntimeError, "No physical 5-second hover"):
            self.judge(self.trajectory(hover_s=1.0))

    def test_a_trajectory_with_a_gap_or_a_late_start_fails(self):
        with self.assertRaisesRegex(RuntimeError, "1 gaps, the first from 13.9 to 15.0 s"):
            self.judge(self.trajectory(gap=(14.0, 15.0)))
        with self.assertRaisesRegex(RuntimeError, "starts at 2.0 s"):
            self.judge(self.trajectory(start=2.0))

    def test_clocks_apart_fail(self):
        truth = self.trajectory()
        with self.assertRaisesRegex(RuntimeError, "clock mismatch"):
            flight_smoke.judge(truth, truth[-1]["time"] + 2.0)

    def test_instance_endpoint_port(self):
        self.assertEqual(flight_smoke.endpoint_for_instance(0), "tcp:127.0.0.1:5760")
        self.assertEqual(flight_smoke.endpoint_for_instance(3), "tcp:127.0.0.1:5790")
        self.assertEqual(flight_smoke.endpoint_for_instance(3, "tcp:127.0.0.1:6000"), "tcp:127.0.0.1:6000")


class MissionEval(unittest.TestCase):
    def _fixture(self):
        sim_meta = {"interior_box": {"x": [10.0, 30.0], "y": [-8.0, 8.0], "z": [0.0, 5.0]}}
        truth = []
        # 0..2s takeoff at (0,0), 2..12s fly into interior x=0->22 and sway y=-2..+2, 12..18s return & land at (0,0)
        for i in range(181):
            t = round(i * 0.1, 1)
            if t < 2.0:
                x, y, z = 0.0, 0.0, 0.05 + 1.075 * t
            elif t < 12.0:
                u = (t - 2.0) / 10.0
                x = 22.0 * u
                y = 2.5 * math.sin(u * math.pi * 2.0)
                z = 2.2
            elif t < 16.0:
                u = (t - 12.0) / 4.0
                x = 22.0 * (1.0 - u)
                y = 0.0
                z = 2.2
            else:
                u = (t - 16.0) / 2.0
                x, y, z = 0.0, 0.0, max(0.05, 2.2 * (1.0 - u))
            denied = x >= 10.0
            truth.append(
                {
                    "time": t,
                    "position": [x, y, z],
                    "velocity": [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    "orientation": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.99],
                    "gps_denied": denied,
                    "contacts": [],
                }
            )
        lio = [{"time": s["time"], "position": [s["position"][0] + 0.03, s["position"][1], s["position"][2]]} for s in truth]
        report = {
            "passed": True,
            "frontiers_visited": 2,
            "interior_free_volume_m3": 240.0,
            "gps_lost_observed": True,
            "ekf_source_switches": [{"sim_time": 6.5, "source": 2}, {"sim_time": 14.5, "source": 1}],
        }
        return truth, lio, report, sim_meta

    def test_lio_error_against_truth(self):
        truth, lio, _, _ = self._fixture()
        rmse, mx = mission_eval.lio_error_against_truth(truth, lio)
        self.assertAlmostEqual(rmse, 0.03, places=3)
        self.assertAlmostEqual(mx, 0.03, places=3)
        self.assertEqual(mission_eval.lio_error_against_truth([], lio), (None, None))

    def test_judge_mission_passes(self):
        truth, lio, report, sim_meta = self._fixture()
        res = mission_eval.judge_mission(truth, lio, report, sim_meta)
        self.assertGreaterEqual(res["interior_travel_m"], 15.0)
        self.assertEqual(res["ekf_source_switches"], 2)
        self.assertLessEqual(res["return_home_error_m"], 0.1)

    def test_judge_mission_rejects_faults(self):
        truth, lio, report, sim_meta = self._fixture()
        with self.assertRaisesRegex(RuntimeError, "critical fault"):
            mission_eval.judge_mission(truth, lio, report, sim_meta, status_texts=["EKF Failsafe"])

        bad_flip = [dict(s, orientation=[1, 0, 0, 0, 1, 0, 0, 0, 0.1]) if i == 50 else s for i, s in enumerate(truth)]
        with self.assertRaisesRegex(RuntimeError, "flipped or crashed"):
            mission_eval.judge_mission(bad_flip, lio, report, sim_meta)

        with self.assertRaisesRegex(RuntimeError, "Source Set 2"):
            mission_eval.judge_mission(truth, lio, report | {"ekf_source_switches": [{"source": 1}]}, sim_meta)

        bad_lio = [{"time": s["time"], "position": [s["position"][0] + 1.5, s["position"][1], s["position"][2]]} for s in truth]
        with self.assertRaisesRegex(RuntimeError, "Odometry accuracy"):
            mission_eval.judge_mission(truth, bad_lio, report, sim_meta)

        bad_home = truth[:-1] + [dict(truth[-1], position=[3.0, 0.0, 0.05])]
        with self.assertRaisesRegex(RuntimeError, "return to home pad"):
            mission_eval.judge_mission(bad_home, lio, report, sim_meta)


class MotionQuality(unittest.TestCase):
    def test_merge_takes_worst_safety_and_mean_other(self):
        r1 = {
            "airborne_contacts": 0,
            "min_clearance_m": 1.8,
            "min_upright_cos": 0.99,
            "lio_rmse_m": 0.06,
            "speed_moving_mean": 1.2,
            "airborne_s": 80.0,
            "mission_passed": 1,
            "stops": [{"overshoot_m": 0.02}],
        }
        r2 = {
            "airborne_contacts": 2,
            "min_clearance_m": 1.1,
            "min_upright_cos": 0.94,
            "lio_rmse_m": 0.14,
            "speed_moving_mean": 1.6,
            "airborne_s": 90.0,
            "mission_passed": 0,
            "stops": [{"overshoot_m": 0.05}],
        }
        merged = motion_quality.merge([r1, r2])
        self.assertEqual(merged["repeats"], 2)
        self.assertEqual(merged["airborne_contacts"], 2)
        self.assertEqual(merged["min_clearance_m"], 1.1)
        self.assertEqual(merged["min_upright_cos"], 0.94)
        self.assertEqual(merged["lio_rmse_m"], 0.14)
        self.assertEqual(merged["mission_passed"], 0)
        self.assertAlmostEqual(merged["speed_moving_mean"], 1.4, places=3)
        self.assertAlmostEqual(merged["airborne_s"], 85.0, places=3)
        self.assertNotIn("stops", merged)

    def test_measure_on_synthetic_run(self):
        import tempfile

        with tempfile.TemporaryDirectory() as td:
            run = Path(td)
            truth_lines = []
            for i in range(60):
                t = round(i * 0.1, 1)
                z = 2.2 if 5 <= i <= 50 else 0.05
                x = max(0.0, (i - 5) * 0.15) if i <= 50 else 6.75
                truth_lines.append(
                    json.dumps(
                        {
                            "time": t,
                            "position": [x, 0.0, z],
                            "velocity": [1.5 if 5 <= i <= 50 else 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                            "orientation": [1, 0, 0, 0, 1, 0, 0, 0, 0.995],
                            "gps_denied": False,
                            "contacts": [],
                        }
                    )
                )
            (run / "ground_truth.jsonl").write_text("\n".join(truth_lines) + "\n")
            (run / "telemetry.jsonl").write_text("")
            (run / "autonomy_report.json").write_text(json.dumps({"events": [], "timing": {}}))
            (run / "world-obstacles.json").write_text(
                json.dumps(
                    {
                        "primitives": [
                            {
                                "type": "box",
                                "name": "wall",
                                "t": [3.0, 4.0, 2.0],
                                "R": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                                "size": [1.0, 1.0, 4.0],
                            }
                        ]
                    }
                )
            )
            m = motion_quality.measure(run)
            self.assertEqual(m["airborne_contacts"], 0)
            self.assertGreater(m["min_clearance_m"], 3.0)
            self.assertGreater(m["airborne_s"], 4.0)


class WorldGen(unittest.TestCase):
    def obstacle_names(self, wbt):
        names = re.findall(r'name "([^"]+)"', wbt)
        names.extend(
            label.replace("_dot_", ".").replace("_minus_", "-") for label in re.findall(r"DEF PART_(\w+) Pose", wbt)
        )
        return names

    def test_drone_proto_uses_sensors_json(self):
        cfg = json.loads((ROOT / "config/sensors.json").read_text())
        proto = generate.drone_proto(cfg, "meshes")
        self.assertIn("PROTO IronlarkDrone", proto)
        self.assertIn('url "meshes/iris.dae"', proto)
        self.assertIn(f"horizontalResolution {cfg['lidar']['horizontal_resolution']}", proto)

    def test_drone_shadow_has_body_arms_and_hubs_without_colliders(self):
        cores = generate._airframe_shadow()
        self.assertEqual(cores.count("geometry Box"), 1 + len(generate.MOTORS))
        self.assertEqual(cores.count("geometry Cylinder"), len(generate.MOTORS))
        self.assertEqual(cores.count("castShadows TRUE"), 1 + 2 * len(generate.MOTORS))
        self.assertNotIn("boundingObject", cores)
        cfg = json.loads((ROOT / "config/sensors.json").read_text())
        self.assertIn(cores, generate.drone_proto(cfg, "meshes"))

    def test_enclosure_corners_meet_without_overlapping(self):
        def capture(name, center, size, appearance, **kwargs):
            return name, (center, size)

        for facing in ("-x", "+x", "-y", "+y"):
            with self.subTest(facing=facing), mock.patch.object(generate.assets, "box_solid", capture):
                solids, _ = generate._enclosure_shell_dir(
                    0, 18, -10, 10, 5.2, 3, facing, "wall", "roof", ("floor", 4), "ceil"
                )
                boxes = dict(solids)
                depth = 0 if facing.endswith("x") else 1
                width = 1 - depth
                for side in ("left", "right"):
                    center, size = boxes[f"cave_wall_{side}"]
                    sign = 1 if side == "left" else -1
                    for end in (f"cave_front_{side}", "cave_wall_back"):
                        other, dims = boxes[end]
                        self.assertAlmostEqual(abs(center[depth] - other[depth]), (size[depth] + dims[depth]) / 2)
                        self.assertAlmostEqual(
                            center[width] + sign * size[width] / 2, other[width] + sign * dims[width] / 2
                        )

    def test_mission_world_has_cave_and_metadata(self):
        wbt, meta = generate.mission_world(seed=7)
        self.assertIn("#VRML_SIM R2025a utf8", wbt)
        for token in (
            "cave_roof",
            "pump_raft",
            "deck_roof",
            "wh_roof",
            "mine_roof",
            "wh_rack_nw",
            "deck_col_0_0",
            "ore_conveyor",
        ):
            self.assertIn(token, wbt)
        self.assertNotIn("boundingObject Cone", wbt)  # ODE-safe colliders
        self.assertNotIn(" Cone {", wbt)
        self.assertIn("gps_denied_box", meta)
        self.assertEqual(len(meta["gps_denied_boxes"]), 4)
        self.assertEqual(len(meta["interior_boxes"]), 4)
        self.assertIn("mission_brief", meta)
        names = self.obstacle_names(wbt)
        self.assertEqual(len(names), len(set(names)), f"duplicate names: {[n for n in names if names.count(n) > 1]}")

    def test_site_landmarks_and_repeatable_geometry(self):
        wbt, meta = generate.mission_world(seed=11, tex_url="custom")
        self.assertEqual((wbt, meta), generate.mission_world(seed=11, tex_url="custom"))
        for name in (
            "intake",
            "gallery",
            "gantry_-10.55",
            "adit_beam",
            "settling_pool",
            "intake_pier",
            "pump_feed_0",
            "weighbridge",
            "load_shed",
            "steam_rack",
            "deck_maintenance",
            "tank_return",
            "service_light_38",
        ):
            self.assertIn(name, self.obstacle_names(wbt))
        for n in range(1, 5):
            self.assertIn(f'url "custom/bay{n}.png"', wbt)
        self.assertEqual(meta["mission_brief"], generate.mission_world(seed=7)[1]["mission_brief"])

    def test_mine_loading_line_in_both_approach_directions(self):
        for world, sign in (("mission", -1), ("canyon", 1)):
            with self.subTest(world=world):
                wbt, _ = generate.build_mission_world(world, seed=7)
                for name in ("loaded_skip", "hopper_gate", "ore_conveyor", "winding_drum", "buffer_stop"):
                    self.assertIn(name, self.obstacle_names(wbt))
                pos = f"translation {sign * 33.3:.3f} 0.000 1.020"
                if world == "mission":
                    self.assertIn(f"DEF PART_loaded_skip Pose {{ {pos}", wbt)
                else:
                    self.assertIn(f'{pos}\n  name "loaded_skip"', wbt)
                self.assertIn("DEF MINE_EXTRACTOR Pose", wbt)
                self.assertNotIn("pillar_center", wbt)

    def test_compound_cells_keep_individual_rotated_obstacles_and_decals(self):
        parts = [generate.assets.box_solid(f"post_{i}", (1, i / 2, 1), (0.2, 0.2, 2), "USE METAL") for i in range(7)]
        pipe = generate.assets.cyl_solid("feed_-1.5", (1, 2, 3), 0.4, 4, "USE METAL", (1, 0, 0, math.pi / 2))
        decal = generate.assets.box_solid("line", (1, 2, 0), (1, 0.01, 0.01), "USE METAL", collide=False)
        cells = list(generate.assets.static_cells([pipe, *parts, decal]))
        self.assertIn(str(decal), cells)
        self.assertNotIn("boundingObject", str(decal))
        self.assertEqual(sum(c.count("DEF PART_") for c in cells), 8)
        self.assertLessEqual(max(c.count("DEF PART_") for c in cells), 6)
        wbt = "\n".join(cells)
        self.assertIn(pipe.name, self.obstacle_names(wbt))
        self.assertEqual(wbt.count(pipe.pose), 2)
        self.assertIn(f"{pipe.pose} children [ {pipe.collider} ]", wbt)

    def test_trim_batch_keeps_pitched_boxes_and_separates_textures(self):
        trim = generate.works.Trim
        boxes = [
            trim((0, 0, 0), (2, 2, 4), generate.works.STEEL, math.pi / 2),
            trim((2, 1, 0), (1, 1, 1), generate.works.STEEL),
        ]
        glass = trim((1, 1, 1), (1, 1, 1), generate.assets.pbr("tex", "glass.png"))
        parts = list(generate.works.batch_trim([*boxes, glass]))
        self.assertIn(glass, parts)
        (mesh,) = [part for part in parts if part != glass]
        self.assertEqual(mesh.count(" -1 "), 12)
        points = mesh.split("point [")[1].split("]")[0].split(",")
        self.assertEqual(len(points), 16)
        for pt in points[:8]:
            x, y, z = map(float, pt.split())
            self.assertAlmostEqual(abs(x), 2, places=4)
            self.assertAlmostEqual(abs(z), 1, places=4)

    def test_discharge_curves_from_pump_to_flange(self):
        pipe = generate.interiors._pump_discharge(0, 27.35)
        points = [tuple(map(float, p.split())) for p in pipe.split("point [")[1].split("]")[0].split(",")]
        # Local -Z faces out of the pump. The final ring must be horizontal
        # and concentric with the upright at world Y=6.45.
        self.assertTrue(all(abs(p[2] - 0.20) < 1e-6 for p in points[:24]))
        for x, y, z in points[-24:]:
            self.assertAlmostEqual(y, 0.49)
            self.assertAlmostEqual(math.hypot(x, z + 0.49), 0.33, places=4)
        self.assertIn("boundingObject Cylinder { height 1.10 radius 0.34 }", pipe)
        self.assertIn("boundingObject Cylinder { height 2.92 radius 0.33 }", pipe)

    def test_pump_hall_and_terrain(self):
        wbt, _ = generate.mission_world()
        for name in ("motor_0", "motor_1", "surge_vessel", "operator_cabin", "switchgear_3"):
            self.assertIn(name, self.obstacle_names(wbt))
        self.assertIn("DEF PUMP_EXTRACTOR Pose", wbt)
        self.assertIn("DEF RIDGE_FOREST Group", wbt)
        self.assertNotIn("trees.png", wbt)
        self.assertNotIn("cave_divider_left", wbt)

    def test_all_four_mission_worlds_build_cleanly(self):
        for name in generate.MISSION_WORLDS:
            wbt, meta = generate.build_mission_world(name, seed=7)
            self.assertIn("#VRML_SIM R2025a utf8", wbt, name)
            self.assertIn("IronlarkDrone", wbt, name)
            self.assertIn("TexturedBackground", wbt, name)
            self.assertEqual(wbt.count("{"), wbt.count("}"), f"unbalanced braces in {name}")
            self.assertEqual(wbt.count("["), wbt.count("]"), f"unbalanced brackets in {name}")
            self.assertEqual(meta["world"], name)
            self.assertIn("gps_denied_box", meta)
            self.assertIn("interior_box", meta)
            self.assertIn("explore_bounds", meta["mission_brief"])
        fw = generate.forest_world(seed=7)
        self.assertEqual(fw.count("{"), fw.count("}"))
        self.assertEqual(fw.count("["), fw.count("]"))

    def test_no_coplanar_box_z_fighting(self):
        """Reject any coplanar overlapping visual Box faces across all mission worlds (including Trim boxes)."""
        with mock.patch.object(generate.works, "batch_trim", lambda parts: parts):
            for world in generate.MISSION_WORLDS:
                with self.subTest(world=world):
                    wbt, _ = generate.build_mission_world(world, seed=7, tex_url="textures")
                    overlaps = _find_coplanar_box_overlaps(_parse_visual_boxes(wbt))
                    self.assertEqual(overlaps, [], f"coplanar z-fighting in {world}: {overlaps[:8]}")


_EYE3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _axis_angle_mat(ax, ay, az, ang):
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    x, y, z = ax / n, ay / n, az / n
    c, s = math.cos(ang), math.sin(ang)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def _mat_mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def _mat_vec(r, v):
    return (
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
        r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
        r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
    )


def _skip_bracket(toks, idx):
    oc, n = toks[idx], len(toks)
    cc = "}" if oc == "{" else "]"
    depth = 1
    idx += 1
    while idx < n and depth > 0:
        depth += (toks[idx] == oc) - (toks[idx] == cc)
        idx += 1
    return idx


def _skip_node_ref(toks, idx):
    n = len(toks)
    if idx < n and toks[idx] == "DEF":
        idx += 2
    if idx < n and toks[idx] == "USE":
        return idx + 2
    idx += 1
    return _skip_bracket(toks, idx) if idx < n and toks[idx] == "{" else idx


def _skip_field_value(toks, idx):
    n = len(toks)
    if idx >= n:
        return idx
    if toks[idx] in ("{", "["):
        return _skip_bracket(toks, idx)
    if toks[idx] in ("DEF", "USE"):
        return _skip_node_ref(toks, idx)
    while idx < n and toks[idx] != "}":
        if toks[idx] in ("{", "["):
            return _skip_bracket(toks, idx)
        if re.match(r"^[a-z][A-Za-z0-9_]*$", toks[idx]):
            return idx
        if (
            re.match(r"^[A-Z]", toks[idx])
            and toks[idx] not in ("TRUE", "FALSE")
            and idx + 1 < n
            and toks[idx + 1] == "{"
        ):
            return _skip_bracket(toks, idx + 1)
        idx += 1
    return idx


def _parse_visual_boxes(wbt):
    toks = re.findall(r'"[^"]*"|[{}\[\]]|[^\s{}\[\]"]+', re.sub(r"#[^\n]*", "", wbt))
    n, boxes = len(toks), []

    def walk(idx, pt, pr, owner):
        if idx < n and toks[idx] == "DEF":
            idx += 2
        if idx < n and toks[idx] == "USE":
            return idx + 2
        if idx >= n:
            return idx
        ntype = toks[idx]
        idx += 1
        if idx >= n or toks[idx] != "{":
            return idx
        idx += 1
        lt, lr, name, children_spans, geom_span, bsz = (0.0, 0.0, 0.0), _EYE3, owner, [], None, None
        while idx < n and toks[idx] != "}":
            fld = toks[idx]
            idx += 1
            if fld == "translation":
                lt = (float(toks[idx]), float(toks[idx + 1]), float(toks[idx + 2]))
                idx += 3
            elif fld == "rotation":
                lr = _axis_angle_mat(float(toks[idx]), float(toks[idx + 1]), float(toks[idx + 2]), float(toks[idx + 3]))
                idx += 4
            elif fld == "name":
                name = toks[idx].strip('"')
                idx += 1
            elif fld == "size" and ntype == "Box":
                bsz = (float(toks[idx]), float(toks[idx + 1]), float(toks[idx + 2]))
                idx += 3
            elif fld == "boundingObject":
                idx = _skip_node_ref(toks, idx)
            elif fld == "children" and idx < n and toks[idx] == "[":
                end = _skip_bracket(toks, idx)
                children_spans.append((idx + 1, end - 1))
                idx = end
            elif fld == "geometry":
                start = idx
                idx = _skip_node_ref(toks, idx)
                geom_span = (start, idx)
            else:
                idx = _skip_field_value(toks, idx)
        idx += 1
        mt = _mat_vec(pr, lt)
        wt = (pt[0] + mt[0], pt[1] + mt[1], pt[2] + mt[2])
        wr = _mat_mul(pr, lr)
        if ntype == "Box" and bsz is not None:
            boxes.append((name, wt, wr, bsz))
        if geom_span is not None:
            walk(geom_span[0], wt, wr, name)
        for cs, ce in children_spans:
            ci = cs
            while ci < ce:
                ci = walk(ci, wt, wr, name)
        return idx

    i = 0
    while i < n:
        if toks[i] == "EXTERNPROTO":
            i += 2
            continue
        i = walk(i, (0.0, 0.0, 0.0), _EYE3, "root")
    return boxes


def _box_faces(c, r, s):
    h = (s[0] * 0.5, s[1] * 0.5, s[2] * 0.5)
    axes = ((r[0][0], r[1][0], r[2][0]), (r[0][1], r[1][1], r[2][1]), (r[0][2], r[1][2], r[2][2]))
    out = []
    for a in range(3):
        u, v = (a + 1) % 3, (a + 2) % 3
        for sg in (-1.0, 1.0):
            nrm = (sg * axes[a][0], sg * axes[a][1], sg * axes[a][2])
            cf = (c[0] + sg * h[a] * axes[a][0], c[1] + sg * h[a] * axes[a][1], c[2] + sg * h[a] * axes[a][2])
            out.append((nrm, nrm[0] * cf[0] + nrm[1] * cf[1] + nrm[2] * cf[2], axes[u], axes[v], cf, h[u], h[v]))
    return out


def _clip_poly(pts, pred, ix):
    if not pts:
        return []
    out, prev = [], pts[-1]
    prev_in = pred(prev)
    for cur in pts:
        cur_in = pred(cur)
        if cur_in:
            if not prev_in:
                out.append(ix(prev, cur))
            out.append(cur)
        elif prev_in:
            out.append(ix(prev, cur))
        prev, prev_in = cur, cur_in
    return out


def _face_overlap_area(f1, f2):
    _, _, u1, v1, c1, hu1, hv1 = f1
    _, _, u2, v2, c2, hu2, hv2 = f2
    poly = []
    for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        dx = c2[0] + su * hu2 * u2[0] + sv * hv2 * v2[0] - c1[0]
        dy = c2[1] + su * hu2 * u2[1] + sv * hv2 * v2[1] - c1[1]
        dz = c2[2] + su * hu2 * u2[2] + sv * hv2 * v2[2] - c1[2]
        poly.append((dx * u1[0] + dy * u1[1] + dz * u1[2], dx * v1[0] + dy * v1[1] + dz * v1[2]))
    fx = lambda val: (lambda a, b: (val, a[1] + ((val - a[0]) / (b[0] - a[0]) if abs(b[0] - a[0]) > 1e-12 else 0.0) * (b[1] - a[1])))
    fy = lambda val: (lambda a, b: (a[0] + ((val - a[1]) / (b[1] - a[1]) if abs(b[1] - a[1]) > 1e-12 else 0.0) * (b[0] - a[0]), val))
    poly = _clip_poly(poly, lambda p: p[0] >= -hu1, fx(-hu1))
    poly = _clip_poly(poly, lambda p: p[0] <= hu1, fx(hu1))
    poly = _clip_poly(poly, lambda p: p[1] >= -hv1, fy(-hv1))
    poly = _clip_poly(poly, lambda p: p[1] <= hv1, fy(hv1))
    if len(poly) < 3:
        return 0.0
    area = sum(poly[k][0] * poly[(k + 1) % len(poly)][1] - poly[(k + 1) % len(poly)][0] * poly[k][1] for k in range(len(poly)))
    return abs(area) * 0.5


def _find_coplanar_box_overlaps(boxes):
    aabbs = []
    for _, c, r, s in boxes:
        hx = 0.5 * (abs(r[0][0]) * s[0] + abs(r[0][1]) * s[1] + abs(r[0][2]) * s[2])
        hy = 0.5 * (abs(r[1][0]) * s[0] + abs(r[1][1]) * s[1] + abs(r[1][2]) * s[2])
        hz = 0.5 * (abs(r[2][0]) * s[0] + abs(r[2][1]) * s[1] + abs(r[2][2]) * s[2])
        aabbs.append((c[0] - hx, c[0] + hx, c[1] - hy, c[1] + hy, c[2] - hz, c[2] + hz))
    faces = [_box_faces(c, r, s) for _, c, r, s in boxes]
    overlaps = []
    for i in range(len(boxes)):
        ai = aabbs[i]
        for j in range(i + 1, len(boxes)):
            aj = aabbs[j]
            if (
                ai[1] + 0.01 < aj[0] or aj[1] + 0.01 < ai[0]
                or ai[3] + 0.01 < aj[2] or aj[3] + 0.01 < ai[2]
                or ai[5] + 0.01 < aj[4] or aj[5] + 0.01 < ai[4]
            ):
                continue
            for f1 in faces[i]:
                for f2 in faces[j]:
                    dot = f1[0][0] * f2[0][0] + f1[0][1] * f2[0][1] + f1[0][2] * f2[0][2]
                    if dot < 0.999 or abs(f1[1] - f2[1]) > 0.003:
                        continue
                    if f1[0][2] < -0.999 and abs(f1[1]) < 0.02:
                        continue
                    if _face_overlap_area(f1, f2) > 1e-4:
                        overlaps.append((boxes[i][0], boxes[j][0], f1[0], round(f1[1], 3)))
    return overlaps


if __name__ == "__main__":
    unittest.main()
