"""Verdict checks: replay, recording completeness, sensor calibration, stream accounting, flight judge, world gen."""

import importlib.util
import json
import math
import re
import sys
import tempfile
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
import motion_quality  # noqa: E402

loader = SourceFileLoader("launcher", str(ROOT / "ironlark"))
launcher = importlib.util.module_from_spec(importlib.util.spec_from_loader("launcher", loader))
loader.exec_module(launcher)


def bag(**extra):
    topics = {topic: [f"{topic}-{i}".encode() for i in range(2)] for topic in check_replay.TOPICS}
    topics.update(extra)
    return topics


class StrictMotionComparison(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.base, self.trial = (Path(folder.name) / name for name in ("old", "new"))
        self.manifest = dict(
            world="mission",
            seed=7,
            mission="demo",
            headless=True,
            dashboard_only=False,
            estimator="EKF3",
            ardupilot_commit="1",
            webots="2",
            webots_clock_patch_sha256="3",
            sitl_image_id="4",
        )
        for run in (self.base, self.trial):
            run.mkdir()
            (run / "manifest.json").write_text(json.dumps(self.manifest))
            (run / "mission-brief.json").write_text("{}")
            (run / "world-obstacles.json").write_text("{}")
            (run / "result.json").write_text(
                json.dumps(
                    dict(
                        passed=True,
                        measurements=dict(
                            lio_rmse_m=0.1,
                            lio_max_error_m=0.3,
                            return_home_error_m=0.05,
                            frontiers_visited=1,
                            interior_free_volume_m3=250,
                        ),
                    )
                )
            )
            (run / "autonomy_report.json").write_text(
                json.dumps(
                    dict(
                        passed=True,
                        nav=dict(brake=1, no_path=0),
                        timing=dict(plan_s_max=0.2, setpoint_gap_p99_s=0.03, setpoint_gap_max_s=0.04),
                    )
                )
            )

    def check_trial(self, **changes):
        stats = dict.fromkeys(
            (*motion_quality.GATE_SAFETY, *motion_quality.GATE_SMOOTH, *motion_quality.GATE_INFO), 1.0
        )
        with mock.patch.object(motion_quality, "measure", side_effect=[stats, dict(stats, **changes)]):
            return motion_quality.strict_gate(self.base, self.trial)[1]

    def test_faster_time_cannot_offset_a_regression_or_missing_data(self):
        self.assertFalse(self.check_trial())
        self.assertFalse(self.check_trial(airborne_s=0.8, min_clearance_m=1.1))
        self.assertTrue(self.check_trial(airborne_s=0.8, tilt_p95_deg=1.01))
        self.assertTrue(self.check_trial(airborne_s=0.8, min_clearance_m=0.999))
        self.assertTrue(self.check_trial(jerk_xy_p95=None))
        self.assertTrue(self.check_trial(speed_dips=float("nan")))

    def test_requires_matching_seed_and_geometry(self):
        (self.trial / "manifest.json").write_text(json.dumps(dict(self.manifest, seed=8)))
        self.assertTrue(self.check_trial())
        (self.trial / "manifest.json").write_text(json.dumps(self.manifest))
        (self.trial / "world-obstacles.json").write_text('{"objects": []}')
        self.assertTrue(self.check_trial())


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
            launcher.sensing_losses(self.account(acknowledged=998)), ["the ROS bridge read 998 of 1000 messages"]
        )
        self.assertEqual(
            launcher.sensing_losses(self.account(acknowledged=None)), ["the ROS bridge never acknowledged the stream"]
        )

    def test_a_lost_bridge_names_the_failure_and_what_it_stranded(self):
        failure = "lost the ROS bridge after 990 messages ([Errno 32] Broken pipe)"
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

        def axis_angle_mat(ax, ay, az, ang):
            n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
            x, y, z = ax / n, ay / n, az / n
            c, s = math.cos(ang), math.sin(ang)
            t = 1.0 - c
            return (
                (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
                (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
                (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
            )

        eye = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

        def mat_mul(a, b):
            return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))

        def mat_vec(r, v):
            return (
                r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
                r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
                r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
            )

        def parse_visual_boxes(wbt):
            toks = re.findall(r'"[^"]*"|[{}\[\]]|[^\s{}\[\]"]+', re.sub(r"#[^\n]*", "", wbt))
            n = len(toks)
            boxes = []

            def skip(idx):
                oc = toks[idx]
                cc = "}" if oc == "{" else "]"
                depth = 1
                idx += 1
                while idx < n and depth > 0:
                    if toks[idx] == oc:
                        depth += 1
                    elif toks[idx] == cc:
                        depth -= 1
                    idx += 1
                return idx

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
                lt = (0.0, 0.0, 0.0)
                lr = eye
                name = owner
                children_spans = []
                geom_span = None
                bsz = None
                while idx < n and toks[idx] != "}":
                    fld = toks[idx]
                    idx += 1
                    if fld == "translation":
                        lt = (float(toks[idx]), float(toks[idx + 1]), float(toks[idx + 2]))
                        idx += 3
                    elif fld == "rotation":
                        lr = axis_angle_mat(
                            float(toks[idx]), float(toks[idx + 1]), float(toks[idx + 2]), float(toks[idx + 3])
                        )
                        idx += 4
                    elif fld == "name":
                        name = toks[idx].strip('"')
                        idx += 1
                    elif fld == "size" and ntype == "Box":
                        bsz = (float(toks[idx]), float(toks[idx + 1]), float(toks[idx + 2]))
                        idx += 3
                    elif fld == "boundingObject":
                        if toks[idx] == "DEF":
                            idx += 2
                        if toks[idx] == "USE":
                            idx += 2
                        else:
                            idx += 1
                            if idx < n and toks[idx] == "{":
                                idx = skip(idx)
                    elif fld == "children":
                        if toks[idx] == "[":
                            s = idx + 1
                            e = skip(idx) - 1
                            children_spans.append((s, e))
                            idx = e + 1
                    elif fld == "geometry":
                        s = idx
                        if toks[idx] == "DEF":
                            idx += 2
                        if toks[idx] == "USE":
                            idx += 2
                        else:
                            idx += 1
                            if idx < n and toks[idx] == "{":
                                idx = skip(idx)
                        geom_span = (s, idx)
                    else:
                        if idx < n and toks[idx] in ("{", "["):
                            idx = skip(idx)
                        elif idx < n and toks[idx] == "DEF":
                            idx += 3
                            if idx < n and toks[idx] == "{":
                                idx = skip(idx)
                        elif idx < n and toks[idx] == "USE":
                            idx += 2
                        else:
                            while idx < n and toks[idx] != "}":
                                if toks[idx] in ("{", "["):
                                    idx = skip(idx)
                                    break
                                if re.match(r"^[a-z][A-Za-z0-9_]*$", toks[idx]):
                                    break
                                if (
                                    re.match(r"^[A-Z]", toks[idx])
                                    and toks[idx] not in ("TRUE", "FALSE")
                                    and idx + 1 < n
                                    and toks[idx + 1] == "{"
                                ):
                                    idx = skip(idx + 1)
                                    break
                                idx += 1
                idx += 1
                mt = mat_vec(pr, lt)
                wt = (pt[0] + mt[0], pt[1] + mt[1], pt[2] + mt[2])
                wr = mat_mul(pr, lr)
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
                i = walk(i, (0.0, 0.0, 0.0), eye, "root")
            return boxes

        def box_faces(c, r, s):
            h = (s[0] * 0.5, s[1] * 0.5, s[2] * 0.5)
            axes = (
                (r[0][0], r[1][0], r[2][0]),
                (r[0][1], r[1][1], r[2][1]),
                (r[0][2], r[1][2], r[2][2]),
            )
            out = []
            for a in range(3):
                u, v = (a + 1) % 3, (a + 2) % 3
                for sg in (-1.0, 1.0):
                    nrm = (sg * axes[a][0], sg * axes[a][1], sg * axes[a][2])
                    cf = (
                        c[0] + sg * h[a] * axes[a][0],
                        c[1] + sg * h[a] * axes[a][1],
                        c[2] + sg * h[a] * axes[a][2],
                    )
                    d = nrm[0] * cf[0] + nrm[1] * cf[1] + nrm[2] * cf[2]
                    out.append((nrm, d, axes[u], axes[v], cf, h[u], h[v]))
            return out

        def face_overlap_area(f1, f2):
            _, _, u1, v1, c1, hu1, hv1 = f1
            _, _, u2, v2, c2, hu2, hv2 = f2
            poly = []
            for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                px = c2[0] + su * hu2 * u2[0] + sv * hv2 * v2[0] - c1[0]
                py = c2[1] + su * hu2 * u2[1] + sv * hv2 * v2[1] - c1[1]
                pz = c2[2] + su * hu2 * u2[2] + sv * hv2 * v2[2] - c1[2]
                poly.append((px * u1[0] + py * u1[1] + pz * u1[2], px * v1[0] + py * v1[1] + pz * v1[2]))

            def clip(pts, pred, ix):
                if not pts:
                    return []
                out = []
                prev = pts[-1]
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

            def fx(val):
                return lambda a, b: (
                    val,
                    a[1] + ((val - a[0]) / (b[0] - a[0]) if abs(b[0] - a[0]) > 1e-12 else 0.0) * (b[1] - a[1]),
                )

            def fy(val):
                return lambda a, b: (
                    a[0] + ((val - a[1]) / (b[1] - a[1]) if abs(b[1] - a[1]) > 1e-12 else 0.0) * (b[0] - a[0]),
                    val,
                )

            poly = clip(poly, lambda p: p[0] >= -hu1, fx(-hu1))
            poly = clip(poly, lambda p: p[0] <= hu1, fx(hu1))
            poly = clip(poly, lambda p: p[1] >= -hv1, fy(-hv1))
            poly = clip(poly, lambda p: p[1] <= hv1, fy(hv1))
            if len(poly) < 3:
                return 0.0
            area = 0.0
            for k in range(len(poly)):
                x1, y1 = poly[k]
                x2, y2 = poly[(k + 1) % len(poly)]
                area += x1 * y2 - x2 * y1
            return abs(area) * 0.5

        with mock.patch.object(generate.works, "batch_trim", lambda parts: parts):
            for world in generate.MISSION_WORLDS:
                with self.subTest(world=world):
                    wbt, _ = generate.build_mission_world(world, seed=7, tex_url="textures")
                    boxes = parse_visual_boxes(wbt)
                    aabbs = []
                    for _, c, r, s in boxes:
                        hx = 0.5 * (abs(r[0][0]) * s[0] + abs(r[0][1]) * s[1] + abs(r[0][2]) * s[2])
                        hy = 0.5 * (abs(r[1][0]) * s[0] + abs(r[1][1]) * s[1] + abs(r[1][2]) * s[2])
                        hz = 0.5 * (abs(r[2][0]) * s[0] + abs(r[2][1]) * s[1] + abs(r[2][2]) * s[2])
                        aabbs.append((c[0] - hx, c[0] + hx, c[1] - hy, c[1] + hy, c[2] - hz, c[2] + hz))
                    faces = [box_faces(c, r, s) for _, c, r, s in boxes]
                    overlaps = []
                    for i in range(len(boxes)):
                        ai = aabbs[i]
                        for j in range(i + 1, len(boxes)):
                            aj = aabbs[j]
                            if (
                                ai[1] + 0.01 < aj[0]
                                or aj[1] + 0.01 < ai[0]
                                or ai[3] + 0.01 < aj[2]
                                or aj[3] + 0.01 < ai[2]
                                or ai[5] + 0.01 < aj[4]
                                or aj[5] + 0.01 < ai[4]
                            ):
                                continue
                            for f1 in faces[i]:
                                for f2 in faces[j]:
                                    if (
                                        f1[0][0] * f2[0][0] + f1[0][1] * f2[0][1] + f1[0][2] * f2[0][2] < 0.999
                                        or abs(f1[1] - f2[1]) > 0.003
                                    ):
                                        continue
                                    if f1[0][2] < -0.999 and abs(f1[1]) < 0.02:
                                        continue
                                    if face_overlap_area(f1, f2) > 1e-4:
                                        overlaps.append((boxes[i][0], boxes[j][0], f1[0], round(f1[1], 3)))
                    self.assertEqual(overlaps, [], f"coplanar z-fighting in {world}: {overlaps[:8]}")


if __name__ == "__main__":
    unittest.main()
