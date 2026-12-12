import re
import socket
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, sleep
import unittest
from unittest.mock import patch

from simulator_session import SimulatorInput, SimulatorSession


class SenderWorkflow(unittest.TestCase):
    def setUp(self):
        directory = self.enterContext(TemporaryDirectory())
        self.profile = Path(directory)
        self.connect(0)
        self.addCleanup(self.close)

    def connect(self, port):
        self.session = SimulatorSession(port, self.profile, "127.0.0.1", playback_rate=12)
        self.socket = socket.create_connection(("127.0.0.1", self.session.port))
        self.socket.setblocking(False)
        self.pending = b""
        self.lines = []
        self.read_until(lambda line: line.startswith("GrblHAL"))

    def close(self):
        self.socket.close()
        self.session.close()

    def read_until(self, predicate):
        deadline = monotonic() + 5
        while monotonic() < deadline:
            self.session.poll()
            try:
                self.pending += self.socket.recv(8192)
            except BlockingIOError:
                pass
            fragments = self.pending.split(b"\r\n")
            self.pending = fragments.pop()
            self.lines.extend(line.decode("ascii") for line in fragments)
            for index, line in enumerate(self.lines):
                if predicate(line):
                    result = self.lines[:index + 1]
                    del self.lines[:index + 1]
                    return result
            sleep(0.002)
        self.fail(f"Timed out waiting for reply. Received {self.lines!r}")

    def command(self, text, expected="ok"):
        self.socket.sendall((text + "\r\n").encode("ascii"))
        reply = self.read_until(lambda line: line == "ok" or line.startswith(("error:", "ALARM:")))
        self.assertEqual(reply[-1], expected, (text, reply))
        if expected == "ok" and self.session.engine.motion and self.session.engine.motion.kind == "Move":
            # Workflow tests use a stopped machine before inspecting position or placing a plate.
            self.socket.sendall(b"G4 P0\n")
            self.read_until(lambda line: line == "ok")
        return reply

    def status(self, byte=b"?"):
        self.socket.sendall(byte)
        return self.read_until(lambda line: line.startswith("<"))[-1]

    def test_line_terminators_blank_lines_and_program_markers(self):
        self.socket.sendall(b"\r\n\n\r   \r\n%\r\nG21\r\n%\r\n?")
        replies = self.read_until(lambda line: line.startswith("<"))
        self.assertEqual(replies[:-1], ["ok"] * 6)
        self.assertFalse(self.session.engine.stream_program)
        self.socket.sendall(b"%\n?")
        self.assertEqual(self.read_until(lambda line: line.startswith("<"))[:-1], ["ok"])
        self.assertTrue(self.session.engine.stream_program)
        self.socket.sendall(b"G2X\x081\n?")
        self.assertEqual(self.read_until(lambda line: line.startswith("<"))[:-1], ["ok"])
        self.assertIn(" G21 ", self.command("$G")[0])

    def test_legacy_realtime_bytes_can_be_kept_in_comments(self):
        self.command("$39=0")
        self.socket.sendall(b"(LITERAL ?!~)\n\x80")
        replies = self.read_until(lambda line: line.startswith("<"))
        self.assertEqual(replies[:-1], ["ok"])
        self.command("$39=1")
        self.socket.sendall(b"(LEGACY ?)\n\x80")
        replies = self.read_until(lambda line: line.startswith("<"))
        self.assertEqual(len(replies), 1)
        self.assertEqual(self.read_until(lambda line: line.startswith("<"))[:-1], ["ok"])

    def test_status_reports_the_executing_line_not_the_queued_line(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"N100 G91 G1 X10 F600\nN110 X10\n?")
            response = self.read_until(lambda line: line.startswith("<"))[-1]
            self.assertIn("|Ln:100|", response)
            clock.return_value += self.session.engine.motion.duration + 0.01
            self.assertIn("|Ln:110|", self.status())
            clock.return_value += 2
            self.assertNotIn("|Ln:", self.status())

    def test_firmware_changes_and_limits_survive_restart(self):
        self.assertIn("[AXS:3:XYZ]", self.command("$I"))
        self.assertTrue(any(line.startswith("[SETTINGGROUP:44|43|") for line in self.command("$EG")))
        self.assertTrue(any(line.startswith("[SETTING:130|44|") for line in self.command("$ES")))
        self.assertTrue(any(line.startswith("130\tX maximum travel\tmm\tfloat\t") for line in self.command("$ESH")))
        self.assertIn("$130=810", self.command("$$"))
        self.command("$5=15")
        self.command("$6=1")
        self.assertNotIn("Pn:", self.status())
        self.command("$6=0")
        self.command("$5=15")
        self.assertIn("$5=15", self.command("$5"))
        self.command("$5=16", "error:52")
        self.socket.sendall(b"$13")
        self.status()
        self.command("0=900")
        self.command("$H")
        self.assertIn("H:1,7", self.status())
        self.assertIn("MPos:1.500,1.500,-1.500", self.status())

        self.session.engine.set_input(SimulatorInput.X_LIMIT)
        self.assertEqual(self.read_until(lambda line: line.startswith("ALARM:"))[-1], "ALARM:1")
        self.assertIn("Pn:X", self.status())
        self.command("$X", "error:45")
        self.session.engine.set_input(SimulatorInput.X_LIMIT, False)
        self.command("$H")
        self.command("G53 G0 X901", "ALARM:2")
        self.assertIn("H:1,7", self.status())
        self.command("$X")
        self.command("G53 G0 X850")
        self.assertIn("MPos:850.000,1.500,-1.500", self.status())

        port = self.session.port
        self.close()
        self.connect(port)
        self.assertIn("$130=900", self.command("$$"))
        self.assertIn("$5=15", self.command("$5"))
        self.assertIn("H:0,0", self.status())
        self.assertNotIn("Pn:", self.status())

    def test_setup_wizard_applies_homing_direction_before_hard_limits(self):
        for command in ("$5=15", "$6=1", "$23=11", "$21=0"):
            self.command(command)

        port = self.session.port
        self.close()
        self.connect(port)
        values = self.command("$$")
        self.assertIn("$23=11", values)
        self.assertIn("$21=0", values)
        self.assertIn("[AXS:3:XYZ]", self.command("$I"))

        self.command("$H")
        status = self.status()
        self.assertIn("H:1,7", status)
        self.assertIn("MPos:1.500,1.500,-1.500", status)
        self.session.engine.set_input(SimulatorInput.X_LIMIT)
        status = self.status()
        self.assertTrue(status.startswith("<Idle|"))
        self.assertIn("Pn:X", status)
        self.session.engine.set_input(SimulatorInput.X_LIMIT, False)

        for command in ("$3=14", "$6=3", "$22=623", "$23=9", "$44=12", "$46=8"):
            self.command(command)
        self.command("$H")
        status = self.status()
        self.assertIn("H:1,7", status)
        self.assertIn("MPos:1.500,-1.500,-1.500", status)

    def test_standard_xyz_probe_updates_work_offset(self):
        self.command("$6=1")
        self.command("$H")
        self.command("G53 G0 X60 Y60 Z-35")
        self.session.engine.place_plate((1, 1), 10, 15, 6.35)
        self.command("G20")
        self.command("#<return_units>=[20+#<_metric>]")
        self.command("G21 G91")
        hits = []
        commands = (
            "G38.2 Z-30 F200", "G0 Z4", "G4 P0.1", "G38.2 Z-5 F75", "G10 L20 Z15", "G0 Z4",
            "G0 X-21.35", "G0 Z-7", "G0 Y0", "G38.2 X30 F150", "G0 X-4", "G38.2 X5 F75",
            "G4 P0.3", "G10 L20 X-13.175", "G0 X-8", "G0 Y-25.35", "G0 X25.35",
            "G38.2 Y30 F150", "G0 Y-4", "G38.2 Y5 F75", "G10 L20 Y-13.175", "G0 Y-4",
            "G0 Z10", "G90 G0 X0 Y0", "G[#<return_units>]",
        )
        for command in commands:
            hits.extend(line for line in self.command(command) if line.startswith("[PRB:"))
        self.assertEqual(len(hits), 6)
        self.assertTrue(all(re.fullmatch(r"\[PRB:.*:1\]", line) for line in hits))
        self.assertIn("[G54:60.000,60.000,-55.000]", self.command("$#"))
        self.assertIn("WCO:60.000,60.000,-55.000", self.status(b"\x87"))
        self.assertIn(" G20 ", self.command("$G")[0])

        port = self.session.port
        self.close()
        self.connect(port)
        self.assertIn("[G54:60.000,60.000,-55.000]", self.command("$#"))

    def test_numbered_job_preamble_cancels_cutter_compensation(self):
        self.command("N5 G21 G90 G17 G94 G40 G49 G80 G54")
        self.assertIn("[GC:G80 G54 G17 G21 G90 G94 M5 M9 T0 F0 S0]", self.command("$G"))
        self.command("N8 G0 Z-25.4")
        self.assertIn(",-25.400|", self.status())
        self.command("N9 G41", "error:20")

    def test_spoilboard_plate_probes_at_board_height_plus_stock_and_plate(self):
        self.command("$H")
        board_z, thickness = -100, 15
        for above_board in (0, 20):
            with self.subTest(above_board=above_board):
                base_z = board_z + above_board
                top_z = base_z + thickness
                self.command(f"G90 G53 G0 X60 Y60 Z{top_z + 5}")
                self.session.engine.place_plate((1, 1), 10, thickness, 6.35, base_z=base_z)
                reply = self.command("G91 G38.2 Z-20 F200")
                self.assertIn(f"[PRB:60.000,60.000,{top_z:.3f}:1]", reply)
                self.command(f"G10 L20 Z{thickness}")
                self.assertIn(f"[G54:0.000,0.000,{base_z:.3f}]", self.command("$#"))

    def test_linear_moves_respect_the_rate_of_each_moving_axis(self):
        self.command("$111=2000")
        self.command("G53 G0 X60 Y60 Z-30")

        for command, feed in (
            ("G53 G1 X160 F20320", 4000),
            ("G53 G0 X60", 4000),
            ("G53 G1 X160 Y160 F20320", 2828),
            ("G53 G1 X60 Y60 F1200", 1200),
            ("G53 G0 X160 Y160", 2828),
        ):
            with self.subTest(command=command), patch("simulator_session.monotonic") as clock:
                clock.return_value = monotonic()
                self.socket.sendall(f"{command}\n?".encode("ascii"))
                status = self.read_until(lambda line: line.startswith("<"))[-1]
                self.assertTrue(status.startswith("<Run|"), status)
                motion = self.session.engine.motion
                clock.return_value += motion.duration / 24
                status = self.status()
                self.assertIn(f"|FS:{feed},0|", status)
                clock.return_value += motion.duration / 12
                self.assertTrue(self.status().startswith("<Idle|"))

    def test_real_time_cut_ramps_and_playback_changes_do_not_move_the_tool(self):
        self.command("$120=100")
        self.command("G53 G0 X60 Y60 Z-30")
        with patch("simulator_session.monotonic") as clock, patch("virtual_controller.monotonic", clock):
            clock.return_value = 100.0
            self.session.engine.set_playback_rate(1)
            self.socket.sendall(b"G91 G1 X20 F600\n?")
            status = self.read_until(lambda line: line.startswith("<"))[-1]
            self.assertIn("|FS:0,0|", status)

            clock.return_value = 100.05
            status = self.status()
            self.assertIn("MPos:60.125,60.000,-30.000", status)
            self.assertIn("|FS:300,0|", status)
            clock.return_value = 101.05
            status = self.status()
            self.assertIn("MPos:70.000,60.000,-30.000", status)
            self.assertIn("|FS:600,0|", status)

            self.session.engine.set_playback_rate(2)
            self.assertEqual(self.status(), status)
            clock.return_value = 101.55
            status = self.status()
            self.assertIn("MPos:79.875,60.000,-30.000", status)
            self.assertIn("|FS:300,0|", status)
            clock.return_value = 101.58
            self.assertIn("MPos:80.000,60.000,-30.000", self.status())

    def test_streamed_moves_acknowledge_before_motion_and_dwell_waits(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G91 G1 X10 F600\nX10\nG4 P1\n?")
            replies = self.read_until(lambda line: line.startswith("<"))
            self.assertEqual(replies[:-1], ["ok", "ok"])
            self.assertIn("|Bf:13,122|", replies[-1])
            self.assertIn("MPos:60.000,60.000,-30.000", replies[-1])
            self.assertIn("Ov:110,100,100", self.status(b"\x91\x87"))
            clock.return_value = 103
            self.assertIn("MPos:80.000,60.000,-30.000", self.status())
            clock.return_value = 105
            self.assertEqual(self.read_until(lambda line: line == "ok"), ["ok"])

    def test_seam_reentry_feed_word_does_not_stall_the_following_moves(self):
        self.command("$H")
        self.command("G10 L2 P1 Z-30")
        self.command("G53 G0 X80.65 Y4.45 Z-26")
        engine = self.session.engine
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(
                b"F0 (Seam re-entry)\nG1 Z-1.616646 F60\nG1 X80.65 Y4.45 Z-2.539 F20320\n"
                b"G1 X81.28 Y4.45 Z-2.54\nG1 X81.28 Y749.5 Z-2.54\n?"
            )
            replies = self.read_until(lambda line: line.startswith("<"))
            self.assertEqual(replies[:-1], ["ok"] * 5)
            self.assertAlmostEqual(engine.motion.duration, 5.617, places=3)
            self.assertTrue(all(move.profile.entry > 0 for move in engine.planner))
            clock.return_value = 100.5
            self.assertIn("MPos:80.650,4.450,-26.499", self.status())
            clock.return_value = 106
            running = self.status()
            self.assertIn("|FS:4000,0|", running)
            self.assertGreater(engine.position[1], 4.45)
            clock.return_value = 118
            self.assertTrue(self.status().startswith("<Idle|MPos:81.280,749.500,-32.540|"))

    def test_rapid_to_seam_plunge_carries_feed_through_the_junction(self):
        self.command("$H")
        self.command("G10 L2 P1 Z-94.986")
        self.command("G53 G0 X81.28 Y749.5 Z-95.908354")
        engine = self.session.engine
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(
                b"\x96N14 G0 Z25.4\nN15 G0 X80.65 Y749.5\nN17 G1 Z-1.616646 F60\n"
                b"N18 G1 X80.65 Y4.45 Z-2.539 F20320\n?"
            )
            self.read_until(lambda line: line.startswith("<Run|"))
            lift, traverse, plunge, _ = (engine.motion, *engine.planner)
            self.assertGreater(lift.profile.exit, 0)
            self.assertAlmostEqual(traverse.profile.exit * 0.5, plunge.profile.entry)
            self.assertAlmostEqual(plunge.profile.entry * 60, 60)
            clock.return_value += (lift.duration + traverse.duration) / 0.5 + 0.001
            report = self.status()
            self.assertIn("|Ln:17|", report)
            self.assertIn("|FS:60,0|", report)
            self.assertLess(engine.position[2], -69.586)

    def test_arcs_check_mode_and_extended_offsets(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G91 G3 X20 Z-5 I10 J0 F600")
        self.assertIn("MPos:80.000,60.000,-35.000", self.status())
        self.command("G2 X-20 R10 F600")
        self.assertIn("MPos:60.000,60.000,-35.000", self.status())
        self.command("G93 G1 X1", "error:22")
        self.command("G93 G1 X1 F60")
        self.command("G10 L2 P9 X5")
        self.command("G59.3")
        self.assertIn("[G59.3:5.000,0.000,0.000]", self.command("$#"))
        self.command("$C")
        self.command("G10 L2 P9 X10")
        self.command("G91 G94 G1 X10 F100")
        self.command("G2 X20 R1", "error:34")
        self.assertTrue(self.status().startswith("<Check|MPos:61.000,60.000,-35.000|"))
        self.command("$C")
        self.assertIn("[G59.3:5.000,0.000,0.000]", self.command("$#"))

    def test_probe_away_detects_release_from_plate(self):
        self.command("G53 G0 X60 Y60 Z-35")
        self.session.engine.place_plate((1, 1), 10, 15, 6.35)
        self.command("G91 G38.2 Z-10 F200")
        report = self.command("G38.4 Z5 F200")
        self.assertIn("[PRB:60.000,60.000,-40.000:1]", report)
        self.assertNotIn("Pn:P", self.status())

    def test_drill_cycles_keep_modal_depth_and_respect_return_plane(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G99 G81 X65 Z-45 R-35 F600")
        self.assertIn("MPos:65.000,60.000,-35.000", self.status())
        self.command("X70")
        self.assertIn("MPos:70.000,60.000,-35.000", self.status())
        self.command("G80")
        self.command("G53 G0 Z-30")
        self.command("G91 G99 G83 X5 Z-6 R-2 Q2 L2 F600")
        self.assertIn("MPos:80.000,60.000,-32.000", self.status())
        self.command("G98 G90 G82 X70 Z-45 R-40 P0.1 F600")
        self.assertIn("MPos:70.000,60.000,-32.000", self.status())
        self.command("G81 X70 Z-30 R-40 F600", "error:54")

    def test_reference_positions_survive_restart_and_check_mode(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G28.1")
        self.command("G53 G0 X70 Y80 Z-40")
        self.command("G30.1")
        self.command("G91 G28 X5")
        self.assertIn("MPos:60.000,80.000,-40.000", self.status())
        self.command("$C")
        self.command("G28.1")
        self.command("$C")
        port = self.session.port
        self.close()
        self.connect(port)
        reports = self.command("$#")
        self.assertIn("[G28:60.000,60.000,-30.000]", reports)
        self.assertIn("[G30:70.000,80.000,-40.000]", reports)
        self.command("G30")
        self.assertIn("MPos:70.000,80.000,-40.000", self.status())

    def test_tool_table_persists_and_offsets_affect_same_block_motion(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G10 L1 P3 X2 Z5 R1.5")
        self.command("G10 L10 P4 Z-33")
        self.command("G10 L2 P9 X60 Y60 Z-30")
        self.command("G10 L11 P5 Z-31")
        self.command("M61 Q3")
        self.command("G43 G0 X60 Y60 Z-30")
        self.assertIn("MPos:62.000,60.000,-25.000", self.status())
        self.command("G43.2 H4")
        self.assertIn("[TLO:2.000,0.000,8.000]", self.command("$#"))
        self.assertIn("[PARAM:5410=3]", self.command("$#=5410"))
        self.command("G43.2 H0", "error:38")
        self.command("G49 G0 X60 Z-30")
        self.assertIn("MPos:60.000,60.000,-30.000", self.status())
        self.command("$C")
        self.command("G10 L1 P3 Z99")
        self.command("$C")
        port = self.session.port
        self.close()
        self.connect(port)
        records = self.command("$#")
        self.assertIn("[T:3|2.000,0.000,5.000|1.500|6,0,0|]", records)
        self.assertIn("[T:5|0.000,0.000,1.000|0.000|6,0,0|]", records)

    def test_cubic_and_quadratic_splines_follow_curves(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G91 G5 X20 I0 J10 P0 Q10 F600\n")
            self.read_until(lambda line: line == "ok")
            duration = self.session.engine.motion.duration
            clock.return_value += duration / 2
            self.assertIn("MPos:70.000,67.500,-30.000", self.status())
            clock.return_value += duration
            self.assertIn("MPos:80.000,60.000,-30.000", self.status())
        self.session.engine.set_playback_rate(12)
        self.command("G5.1 X20 I10 J10 F600")
        self.assertIn("MPos:100.000,60.000,-30.000", self.status())
        self.command("G5.1 X20 J10 F600", "error:28")

    def test_axis_scaling_applies_to_moves_and_can_be_canceled(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G51 X60 Y60 Z-30 P2")
        self.command("G90 G1 X65 Y65 F600")
        self.assertIn("MPos:70.000,70.000,-30.000", self.status())
        self.assertIn("|Sc:XYZ", self.status())
        self.command("G91 G3 X10 I5 F600")
        self.assertIn("MPos:90.000,70.000,-30.000", self.status())
        self.command("G50")
        self.command("G91 G1 X5 F600")
        self.assertIn("MPos:95.000,70.000,-30.000", self.status())
        self.assertNotIn("|Sc:", self.status())

    def test_g92_persistence_and_restore(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G92 X10")
        self.command("G92.2")
        self.assertIn("WCO:0.000,0.000,0.000", self.status())
        self.command("G92.3")
        self.assertIn("WCO:50.000,0.000,0.000", self.status())
        port = self.session.port
        self.close()
        self.connect(port)
        self.assertIn("[G92:50.000,0.000,0.000]", self.command("$#"))
        self.command("G92.1")
        self.command("G92.3")
        self.assertIn("[G92:0.000,0.000,0.000]", self.command("$#"))

    def test_saved_startup_lines_run_after_reset_and_homing(self):
        self.command("$N0=G43.1 Z3|G20")
        self.command("$N1=G41", "error:20")
        self.assertIn("$N0=G43.1Z3|G20", self.command("$N"))
        self.assertIn("G21", self.command("$G")[0])
        self.socket.sendall(b"\x18")
        startup = self.read_until(lambda line: line == ">G20:ok")
        self.assertTrue(startup[0].startswith("GrblHAL "))
        self.assertIn(">G43.1Z3:ok", startup)
        self.assertIn(" G20 ", self.command("$G")[0])
        self.command("G21")
        self.command("$H")
        self.assertIn(">G43.1Z3:ok", self.read_until(lambda line: line == ">G20:ok"))
        self.command("$N0=")
        self.assertIn("$N0=", self.command("$N"))

    def test_ngc_numbered_parameters_and_degree_expressions(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("#31=[2**3+SIN[30]*4]")
        self.assertIn("[PARAM:31=10]", self.command("$#=31"))
        self.command("G91 G1 X[#31+[1LT2 AND 3GE3]+#30] F600")
        self.assertIn("MPos:71.000,60.000,-30.000", self.status())
        self.assertIn("[PARAM:5420=71]", self.command("$#=5420"))
        self.assertIn("[PARAM:_x=71]", self.command("$#=_X"))
        self.command("#5420=1", "error:20")
        self.command("#31=[1/0]", "error:72")

    def test_file_macros_nest_repeat_and_restore_local_state(self):
        folder = self.profile / str(self.session.port) / "macros"
        folder.mkdir(parents=True)
        (folder / "P100.macro").write_text("M73\nG91 G1 X#24 F600\nM98 P101 L2\nM99\nG0 Z0\n", encoding="ascii")
        (folder / "P101.macro").write_text("#31=[#31+1]\n#24=99\nG91 G1 Y1 F600\nM99\n", encoding="ascii")
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("#24=10")
        self.command("G65 P100 X5")
        self.assertIn("MPos:65.000,62.000,-30.000", self.status())
        self.assertIn(" G90 ", self.command("$G")[0])
        self.assertIn("[PARAM:24=10]", self.command("$#=24"))
        self.assertIn("[PARAM:31=2]", self.command("$#=31"))
        self.command("G65 P199", "error:84")
        self.command("M99", "error:80")

    def test_virtual_atc_macro_completes_tool_selection(self):
        folder = self.profile / str(self.session.port) / "macros"
        folder.mkdir(parents=True)
        (folder / "tc.macro").write_text("M73\n#31=#<_selected_tool>\nM64 P0\nM99\n", encoding="ascii")
        self.command("T4 M6")
        self.assertIn("|T:4|", self.status())
        self.assertIn("[PARAM:31=4]", self.command("$#=31"))
        self.assertTrue(self.session.engine.digital_outputs[0])

    def test_macro_flow_control_and_return_values(self):
        folder = self.profile / str(self.session.port) / "macros"
        folder.mkdir(parents=True)
        (folder / "P100.macro").write_text(
            "O100 SUB\n#31=0\nO1 REPEAT [3]\n#31=[#31+1]\nO1 ENDREPEAT\n"
            "O2 WHILE [#31 LT 7]\n#31=[#31+1]\nO3 IF [#31 EQ 5]\nO2 CONTINUE\n"
            "O3 ELSEIF [#31 EQ 6]\nO2 BREAK\nO3 ELSE\n#32=[#32+1]\nO3 ENDIF\nO2 ENDWHILE\n"
            "O100 RETURN [#31+10]\nO100 ENDSUB\n", encoding="ascii")
        (folder / "P101.macro").write_text("O1 IF [1]\n", encoding="ascii")
        self.command("G65 P100")
        self.assertIn("[PARAM:31=6]", self.command("$#=31"))
        self.assertIn("[PARAM:32=1]", self.command("$#=32"))
        self.assertIn("[PARAM:_value=16]", self.command("$#=_VALUE"))
        self.command("#1=45")
        self.command("G65 P101 X5", "error:81")
        self.assertIn("[PARAM:1=45]", self.command("$#=1"))

    def test_modal_macro_runs_after_each_move_until_canceled(self):
        folder = self.profile / str(self.session.port) / "macros"
        folder.mkdir(parents=True)
        (folder / "P100.macro").write_text("M73\nG91 G1 Y#25 F600\nM99\n", encoding="ascii")
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G66 P100 Y2")
        self.command("G91 G1 X5 F600")
        self.assertIn("MPos:65.000,62.000,-30.000", self.status())
        self.command("X5")
        self.assertIn("MPos:70.000,64.000,-30.000", self.status())
        self.command("G67")
        self.command("X5")
        self.assertIn("MPos:75.000,64.000,-30.000", self.status())

    def test_builtin_macros_read_settings_tool_offsets_and_parameters(self):
        self.command("G65 P1 Q110 S3000")
        self.assertIn("[PARAM:_value=3000]", self.command("$#=_VALUE"))
        self.command("G10 L1 P4 Z12")
        self.command("G65 P2 Q4 R2")
        self.assertIn("[PARAM:_value=12]", self.command("$#=_VALUE"))
        self.command("G65 P3 I31 Q42")
        self.command("G65 P3 I31")
        self.assertIn("[PARAM:_value=42]", self.command("$#=_VALUE"))

    def test_software_safety_door_holds_motion_and_accessories_until_cycle_start(self):
        self.command("$392=0")
        self.command("$393=0")
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("M3 S1200")
        self.command("M8")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G91 G1 X20 F600\n")
            self.read_until(lambda line: line == "ok")
            clock.return_value = 100.5
            door = self.status(b"\x84?")
            self.assertTrue(door.startswith("<Door:0|"), door)
            self.assertNotIn("|A:", door)
            clock.return_value = 101.5
            self.assertEqual(self.status(), door)
            resumed = self.status(b"~?")
            self.assertTrue(resumed.startswith("<Run|"), resumed)
            self.assertIn("|A:SF", resumed)
            clock.return_value = 104
            self.assertIn("MPos:80.000,60.000,-30.000", self.status())

    def test_physical_door_parks_and_reparks_without_losing_queued_motion(self):
        self.command("$H")
        for setting in ("$41=3", "$56=4", "$57=600", "$59=1200", "$392=0", "$393=0"):
            self.command(setting)
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("M3 S1200")
        engine = self.session.engine
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock, patch("virtual_controller.monotonic", clock):
            self.socket.sendall(b"G91 G1 X20 F600\nX10\n?")
            self.read_until(lambda line: line.startswith("<"))
            clock.return_value = 100.5
            engine.set_input(SimulatorInput.SAFETY_DOOR)
            retracting = self.status()
            self.assertTrue(retracting.startswith("<Door:2|"), retracting)
            self.assertIn("|Pn:D|", retracting)
            self.assertIn("|A:S", retracting)
            paused_x = engine.position[0]

            def finish_leg():
                clock.return_value += engine.motion.duration + 0.01
                return self.status()

            finish_leg()
            parked = finish_leg()
            self.assertTrue(parked.startswith("<Door:1|"), parked)
            self.assertIn(",-5.000|", parked)
            self.assertNotIn("|A:S", parked)
            self.assertEqual(self.status(b"~?"), parked)
            engine.set_input(SimulatorInput.SAFETY_DOOR, False)
            self.assertTrue(self.status().startswith("<Door:0|"))
            self.assertTrue(self.status(b"~?").startswith("<Door:3|"))

            clock.return_value += 0.2
            engine.set_input(SimulatorInput.SAFETY_DOOR)
            self.assertTrue(self.status().startswith("<Door:2|"))
            self.assertTrue(finish_leg().startswith("<Door:1|"))
            engine.set_input(SimulatorInput.SAFETY_DOOR, False)
            self.assertTrue(self.status(b"~?").startswith("<Door:3|"))
            finish_leg()
            self.assertTrue(finish_leg().startswith("<Run|"))
            self.assertAlmostEqual(engine.position[0], paused_x)
            self.assertAlmostEqual(engine.position[2], -30)
            clock.return_value += 4
            self.assertIn("MPos:90.000,60.000,-30.000", self.status())

    def test_door_parking_override_and_unhomed_axis_skip_parking(self):
        self.command("$41=3")
        self.command("G53 G0 X60 Y60 Z-30")
        engine = self.session.engine
        engine.set_input(SimulatorInput.SAFETY_DOOR)
        self.assertTrue(self.status().startswith("<Door:1|"))
        self.assertIn(",-30.000|", self.status())
        engine.set_input(SimulatorInput.SAFETY_DOOR, False)
        self.status(b"~?")
        self.command("$H")
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("M56 P0")
        engine.set_input(SimulatorInput.SAFETY_DOOR)
        self.assertTrue(self.status().startswith("<Door:1|"))
        self.assertIn(",-30.000|", self.status())

    def test_homing_locate_pass_count_and_door_alarm(self):
        self.command("$43=0", "error:52")
        self.command("$43=3")
        with patch("simulator_session.monotonic", return_value=100) as clock, patch("virtual_controller.monotonic", clock):
            self.socket.sendall(b"$HZ\n?")
            self.assertTrue(self.read_until(lambda line: line.startswith("<"))[-1].startswith("<Home|"))
            phases = self.session.engine.home_phases
            self.assertEqual(sum(leg.stage == "locate" for leg in phases), 3)
            self.session.engine.set_input(SimulatorInput.SAFETY_DOOR)
            self.assertEqual(self.read_until(lambda line: line.startswith("ALARM:"))[-1], "ALARM:7")

    def test_homing_group_stops_each_axis_when_its_switch_triggers(self):
        self.command("$44=3")
        self.command("$45=0")
        self.command("G53 G0 X20 Y80 Z-30")
        engine = self.session.engine
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"$H\n?")
            self.read_until(lambda line: line.startswith("<Home|"))
            clock.return_value += engine.motion.duration + 0.01
            stopped_x = self.status()
            self.assertIn("MPos:0.000,60.000,-30.000", stopped_x)
            self.assertIn("|Pn:X|", stopped_x)
            clock.return_value += engine.motion.duration / 2
            self.assertIn("MPos:0.000,30.000,-30.000", self.status())
            for _ in range(12):
                if engine.motion is None:
                    break
                clock.return_value += engine.motion.duration + 0.01
                self.session.poll()
            self.read_until(lambda line: line == "ok")
            self.assertIn("MPos:1.500,1.500,-30.000", self.status())

    def test_homing_reports_missing_contact_and_preserves_other_homed_axes(self):
        self.command("$HX")
        engine = self.session.engine
        engine.set_homing_switch_available("Z", False)
        self.command("$HZ", "ALARM:9")
        self.assertIn("|H:0,1|", self.status())

    def test_sixth_homing_group_uses_per_axis_seek_and_locate_rates(self):
        for setting in ("$44=0", "$45=0", "$49=4", "$25=1200"):
            self.command(setting)
        self.assertIn("$192=1200", self.command("$192"))
        self.command("$22=587")
        self.command("$25=1300", "error:53")
        self.command("$192=300")
        self.command("$182=90")
        self.command("G53 G0 X60 Y60 Z-30")
        engine = self.session.engine
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"$H\n?")
            self.read_until(lambda line: line.startswith("<Home|"))
            self.assertEqual(engine.motion.peak_feed, 300)
            self.assertTrue(any(leg.stage == "locate" and leg.feed == 90 for leg in engine.home_phases))
            for _ in range(10):
                if engine.motion is None:
                    break
                clock.return_value += engine.motion.duration + 0.01
                self.session.poll()
            self.read_until(lambda line: line == "ok")
            self.assertIn("MPos:60.000,60.000,-1.500", self.status())
            self.assertIn("|H:1,4|", self.status())

    def test_homing_accepts_injected_contact_then_detects_stuck_pull_off(self):
        self.command("G53 G0 X60 Y60 Z-30")
        engine = self.session.engine
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock, patch("virtual_controller.monotonic", clock):
            self.socket.sendall(b"$HZ\n?")
            self.read_until(lambda line: line.startswith("<Home|"))
            clock.return_value += 0.2
            engine.set_input(SimulatorInput.Z_LIMIT)
            self.assertEqual(engine.home_leg.stage, "debounce")
            contact_z = engine.position[2]
            for _ in range(2):
                clock.return_value += engine.motion.duration + 0.01
                self.session.poll()
            self.assertEqual(self.read_until(lambda line: line.startswith("ALARM:"))[-1], "ALARM:8")
            self.assertAlmostEqual(engine.position[2], contact_z - engine.settings[27])

    def test_reset_interrupts_homing_with_the_reset_alarm(self):
        with patch("simulator_session.monotonic", return_value=100):
            self.socket.sendall(b"$HZ\n?\x18")
            replies = self.read_until(lambda line: line == "ALARM:6")
            self.assertTrue(replies[0].startswith("<Home|"))
            self.assertTrue(any(line.startswith("GrblHAL ") for line in replies))
            self.assertTrue(self.status().startswith("<Alarm|"))

    def test_door_restore_waits_for_spindle_and_coolant(self):
        self.command("M3 S1200")
        self.command("M8")
        self.command("$392=0.5")
        self.command("$393=0.25")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.assertTrue(self.status(b"\x84?").startswith("<Door:0|"))
            restoring = self.status(b"~?")
            self.assertTrue(restoring.startswith("<Door:3|"))
            self.assertIn("|A:SF", restoring)
            clock.return_value = 100.7
            self.assertTrue(self.status().startswith("<Door:3|"))
            clock.return_value = 100.8
            self.assertTrue(self.status().startswith("<Idle|"))

    def test_manual_tool_change_suspends_and_restores_stream(self):
        self.command("T7 M6", "error:46")
        self.command("$H")
        self.command("G53 G0 X60 Y60 Z-30")
        self.socket.sendall(b"T7 M6\nG91 G0 X10\n?")
        replies = self.read_until(lambda line: line.startswith("<"))
        self.assertEqual(len(replies), 1)
        self.assertTrue(replies[0].startswith("<Run|"))
        deadline = monotonic() + 5
        while monotonic() < deadline:
            status = self.status()
            if status.startswith("<Tool|"):
                break
            sleep(0.002)
        self.assertTrue(status.startswith("<Tool|MPos:60.000,60.000,-1.500|"), status)
        self.socket.sendall(b"\xa3")
        self.command("G91 G0 X5", "error:40")
        self.command("$J=G91 X5 F600")
        while self.session.engine.motion is not None:
            self.status()
        self.command("G43.1 Z2")
        self.socket.sendall(b"~")
        self.assertEqual(self.read_until(lambda line: line == "ok"), ["ok"])
        self.assertEqual(self.read_until(lambda line: line == "ok"), ["ok"])
        self.command("G4 P0")
        self.assertIn("MPos:70.000,60.000,-28.000", self.status())
        self.assertIn("|T:7|", self.status())
        self.command("M61 Q3")
        self.assertIn("|T:3|", self.status())

    def test_semiautomatic_toolsetter_probes_and_restores_with_measured_offset(self):
        self.command("$H")
        self.command("$341=3")
        self.command("$343=200")
        self.command("G10 L2 P9 X60 Y60 Z-35")
        self.command("G53 G0 X60 Y60 Z-30")
        for tool, z in ((7, -40), (8, -42)):
            self.session.engine.place_plate((1, 1), 10, 15, 6.35, base_z=z - 15)
            self.socket.sendall(f"T{tool} M6\n".encode("ascii"))
            deadline = monotonic() + 5
            while monotonic() < deadline and not self.status().startswith("<Tool|"):
                sleep(0.002)
            self.assertTrue(self.status().startswith("<Tool|"))
            self.socket.sendall(b"\xa3~")
            reports = self.read_until(lambda line: line == "ok")
            self.assertEqual(reports.count(f"[PRB:60.000,60.000,{z:.3f}:1]"), 2)
        self.assertIn("MPos:60.000,60.000,-32.000", self.status())
        self.assertIn("[TLO:0.000,0.000,-2.000]", self.command("$#"))

    def test_manual_g59_3_toolsetter_waits_for_probe(self):
        self.command("$H")
        self.command("$341=2")
        self.command("$343=200")
        self.command("G10 L2 P9 X60 Y60 Z-35")
        self.command("G53 G0 X60 Y60 Z-30")
        self.session.engine.place_plate((1, 1), 10, 15, 6.35, base_z=-55)
        self.socket.sendall(b"T7 M6\n")
        deadline = monotonic() + 5
        while monotonic() < deadline and not self.status().startswith("<Tool|"):
            sleep(0.002)
        self.assertTrue(self.status().startswith("<Tool|MPos:60.000,60.000,-35.000|"))
        self.socket.sendall(b"\xa3~")
        self.read_until(lambda line: line == "[MSG:Perform a probe with $TPW first!]")
        self.assertIn("[MSG:Press cycle start to continue.]", self.command("$TPW"))
        self.socket.sendall(b"~")
        self.read_until(lambda line: line == "ok")
        self.assertIn("MPos:60.000,60.000,-30.000", self.status())

    def test_accessory_modes_and_realtime_toggles(self):
        self.command("M3 S1200")
        self.command("M7")
        self.command("M8")
        self.assertIn("|A:SFM", self.status())
        self.assertIn("|A:SM", self.status(b"\xa0?"))
        status = self.status(b"\x9a\xa1?")
        self.assertIn("|A:S", status)
        self.assertIn("|FS:0,1320|", status)
        self.command("M5")
        self.assertNotIn("|A:", self.status())

    def test_constant_laser_power_is_bound_to_each_queued_cut(self):
        self.command("$32=1")
        self.command("$30=1000")
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("M3 S150")
        self.assertIn("|FS:0,0|", self.status())
        engine = self.session.engine
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G91 G1 X10 F600 S200\nX10 S600\nG0 X10 S900\n?")
            replies = self.read_until(lambda line: line.startswith("<"))
            self.assertEqual(replies[:-1], ["ok", "ok", "ok"])
            self.assertIn("|FS:0,200|", replies[-1])
            self.assertGreater(engine.motion.profile.exit, 0)
            clock.return_value += engine.motion.duration + 0.01
            self.assertIn(",600|", self.status())
            clock.return_value += engine.motion.duration
            rapid = self.status()
            self.assertTrue(rapid.startswith("<Run|"))
            self.assertNotIn("|A:S", rapid)
            self.assertEqual(engine.laser_output()[1], 0)
            clock.return_value += engine.motion.duration
            self.assertIn("|FS:0,0|", self.status())
        self.command("G1")
        self.assertIn("|FS:0,900|", self.status())
        self.command("S0")
        self.assertIn("|FS:0,0|", self.status())

    def test_dynamic_laser_power_scales_with_feed_and_cuts_off_on_hold(self):
        self.command("$32=1")
        self.command("$30=1000")
        self.command("$120=100")
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("M4 S800")
        engine = self.session.engine
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock, patch("virtual_controller.monotonic", clock):
            self.socket.sendall(b"G91 G1 X20 F600\n?")
            self.assertIn("|FS:0,0|", self.read_until(lambda line: line.startswith("<"))[-1])
            clock.return_value = 100.05
            self.assertIn("|FS:300,400|", self.status())
            engine.set_playback_rate(2)
            self.assertIn("|FS:300,400|", self.status())
            self.assertIn("|FS:300,440|", self.status(b"\x9a?"))
            held = self.status(b"!?")
            self.assertTrue(held.startswith("<Hold:0|"))
            self.assertIn("|FS:0,0|", held)
            clock.return_value = 101
            self.assertIn("|FS:300,440|", self.status(b"~?"))
            clock.return_value = 104
            self.assertIn("|FS:0,0|", self.status())
        self.command("G95", "error:20")

    def test_program_end_actions_select_wcs_and_reset_overrides_independently(self):
        self.command("$60=0")
        self.command("G55 M3 S500")
        self.assertIn("Ov:110,50,110", self.status(b"\x91\x96\x9a?"))
        self.assertIn("[MSG:Pgm End]", self.command("M2"))
        kept = self.status()
        self.assertIn("WCS:G55", kept)
        self.assertIn("Ov:110,50,110", kept)
        self.assertIn("|FS:0,0|", kept)
        self.command("$60=3")
        self.command("M30")
        restored = self.status()
        self.assertIn("WCS:G54", restored)
        self.assertIn("Ov:100,100,100", restored)

    def test_auxiliary_outputs_synchronize_to_motion_start(self):
        self.command("G53 G0 X60 Y60 Z-30")
        engine = self.session.engine
        self.command("M64 P1")
        self.assertTrue(engine.digital_outputs[1])
        self.command("M65 P1")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G91 G1 X10 F600\nM62 P1\nG1 X10 M67 E2 Q25\n?")
            replies = self.read_until(lambda line: line.startswith("<"))
            self.assertEqual(replies[:-1], ["ok", "ok", "ok"])
            self.assertFalse(engine.digital_outputs[1])
            self.assertEqual(engine.analog_outputs[2], 0)
            clock.return_value += engine.motion.duration + 0.01
            self.assertTrue(self.status().startswith("<Run|"))
            self.assertTrue(engine.digital_outputs[1])
            self.assertEqual(engine.analog_outputs[2], 25)
            clock.return_value += 3
            self.assertTrue(self.status().startswith("<Idle|"))
        self.command("M68 E2 Q5")
        self.assertEqual(engine.analog_outputs[2], 5)

    def test_auxiliary_input_wait_reports_edge_and_timeout(self):
        engine = self.session.engine
        engine.set_auxiliary_input(1, 2.5, analog=True)
        self.command("M66 E1 L0")
        self.assertIn("[PARAM:5399=2.5]", self.command("$#=5399"))
        self.socket.sendall(b"M66 P0 L1 Q2\n?")
        self.assertEqual(len(self.read_until(lambda line: line.startswith("<"))), 1)
        engine.set_auxiliary_input(0, True)
        self.assertEqual(self.read_until(lambda line: line == "ok"), ["ok"])
        self.assertIn("|In:1", self.status())
        self.command("M66 P0 L2 Q0.01")
        self.assertIn("|In:-1", self.status())

    def test_program_override_controls_and_realtime_stop(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.assertIn("Ov:110,100,110", self.status(b"\x91\x9a?"))
        self.command("M49")
        self.assertIn("Ov:100,100,100", self.status(b"\x91\x9a?"))
        self.command("M50 P1")
        self.assertIn("Ov:110,100,100", self.status(b"\x91\x9a?"))
        self.command("M53 P0")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G91 G1 X40 F600\nX40\n")
            self.read_until(lambda line: line == "ok")
            self.read_until(lambda line: line == "ok")
            clock.return_value = 100.5
            self.assertTrue(self.status(b"!?").startswith("<Run|"))
            self.socket.sendall(b"\x19")
            self.read_until(lambda line: line == "[MSG:Stop]")
            stopped = self.status()
            self.assertTrue(stopped.startswith("<Idle|"))
            clock.return_value = 110
            self.assertEqual(self.status(), stopped)

    def test_single_block_waits_at_each_sender_block(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"\x89G91 G1 X5 F600\nX5\n?")
            self.assertTrue(self.read_until(lambda line: line.startswith("<"))[-1].startswith("<Run|"))
            clock.return_value = 101
            self.assertTrue(self.status().startswith("<Hold:0|MPos:65.000,60.000,-30.000|"))
            self.socket.sendall(b"~")
            status = self.status()
            if status.startswith("<Idle|"):
                status = self.status()
            self.assertTrue(status.startswith("<Run|"), status)
            clock.return_value = 102
            self.assertTrue(self.status().startswith("<Hold:0|MPos:70.000,60.000,-30.000|"))

    def test_lookahead_carries_feed_through_straight_junction_and_stops_for_reversal(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G91 G1 X10 F600\nX10\nX-10\n?")
            self.assertEqual(self.read_until(lambda line: line.startswith("<"))[:-1], ["ok", "ok", "ok"])
            engine = self.session.engine
            self.assertAlmostEqual(engine.motion.profile.exit, 10)
            self.assertAlmostEqual(engine.planner[0].profile.entry, 10)
            self.assertEqual(engine.planner[0].profile.exit, 0)
            clock.return_value += engine.motion.duration + 0.001
            self.assertIn("|FS:600,0|", self.status())
            self.assertAlmostEqual(engine.position[0], 70.01)

    def test_spindle_synchronized_motion_and_rigid_tap_reversal(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G33 Z-35 K1", "error:41")
        self.command("M3 S600")
        self.command("G95 G1 X65 F0.5")
        self.assertIn("G95", self.command("$G")[0])
        self.command("G94 G33 Z-35 K1")
        self.assertIn("MPos:65.000,60.000,-35.000", self.status())
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G33.1 Z-40 K1 I1.5\n?")
            self.assertIn("|A:S", self.read_until(lambda line: line.startswith("<"))[-1])
            clock.return_value += 0.6
            reverse = self.status()
            self.assertIn("|A:C", reverse)
            self.assertIn(",900|", reverse)
            clock.return_value += 1
            self.read_until(lambda line: line == "ok")
            self.assertIn("MPos:65.000,60.000,-35.000", self.status())

    def test_lathe_diameter_mode_and_constant_surface_speed(self):
        self.command("G7", "error:20")
        self.command("$32=2")
        self.command("G18 G7 G53 G0 X100 Y60 Z-30")
        self.assertIn("MPos:50.000,60.000,-30.000", self.status())
        self.command("G96 D500 S100 M3")
        self.assertIn("|FS:0,318|", self.status())
        self.command("G95 G1 X50 F0.5")
        self.assertIn("MPos:25.000,60.000,-30.000", self.status())
        self.assertIn("|FS:0,500|", self.status())
        self.assertIn("G7 G96", self.command("$G")[0])
        self.command("G8 G97 S250")
        self.command("G91 G94 G1 X5 F600")
        self.assertIn("MPos:30.000,60.000,-30.000", self.status())
        self.assertIn("|FS:0,250|", self.status())

    def test_lathe_threading_cycle_runs_progressive_synchronized_passes(self):
        self.command("$32=2")
        self.command("G53 G0 X60 Y60 Z-30")
        self.command("G97 M3 S600")
        self.command("G76 P2 Z-40 I-1 J0.5 K1.5", "error:42")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G18 G76 P2 Z-40 I-1 J0.5 K1.5 H1 L3 E1\n?")
            self.assertTrue(self.read_until(lambda line: line.startswith("<"))[-1].startswith("<Run|"))
            engine = self.session.engine
            cuts = [phase for phase in (engine.motion, *engine.motion_phases) if phase.spindle_multiplier]
            self.assertEqual(len(cuts), 12)
            self.assertEqual([cuts[i].target[0] for i in (0, 3, 6, 9)], [58.5, 58.0, 57.5, 57.5])
            for _ in range(25):
                if engine.motion is None:
                    break
                clock.return_value += engine.motion.duration + 0.01
                self.session.poll()
            self.read_until(lambda line: line == "ok")
            self.assertIn("MPos:60.000,60.000,-40.000", self.status())

    def test_arc_interpolates_helix_and_program_pause_waits_for_resume(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G91 G3 X20 Z-5 I10 F600 M0\nG0 Z5\n?")
            self.read_until(lambda line: line.startswith("<Run|"))
            duration = self.session.engine.motion.duration
            clock.return_value += duration / 2
            self.assertIn("MPos:70.000,50.000,-32.500", self.status())
            clock.return_value += duration
            self.assertTrue(self.status().startswith("<Hold:0|MPos:80.000,60.000,-35.000|"))
            self.assertTrue(self.status(b"~?").startswith("<Idle|"))
            self.assertTrue(self.status().startswith("<Run|"))
            clock.return_value += 1
            self.assertTrue(self.status().startswith("<Idle|MPos:80.000,60.000,-30.000|"))

    def test_long_jog_acknowledges_acceptance_and_can_be_canceled(self):
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.command("$J=G91 G21 X20 F600")
            self.assertTrue(self.status().startswith("<Jog|"))
            clock.return_value = 101
            self.socket.sendall(b"\x85?")
            emissions = self.read_until(lambda line: line.startswith("<"))
            self.assertEqual(len(emissions), 1)
            self.assertTrue(emissions[0].startswith("<Idle|"))

    def test_jog_toward_a_homed_boundary_is_an_acknowledged_noop(self):
        self.command("$H")
        for _ in range(3):
            self.command("$J=G21 G91 X-1 F3000")
            self.assertIn("MPos:1.500,1.500,-1.500", self.status())
        self.command("$J=G21 G91 X0 F3000", "error:33")
        self.command("$J=G21 G91 X1 F3000")
        self.command("G4 P0")
        self.assertIn("MPos:2.500,1.500,-1.500", self.status())

    def test_jog_cancel_clears_remaining_jog_commands_but_keeps_program_lines(self):
        self.command("G53 G0 X60 Y60 Z-30")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"$J=G21 G91 Z-90 F1500\n$J=G21 G91 Z-10 F1500\nG21\n?")
            self.assertEqual(self.read_until(lambda line: line.startswith("<"))[:-1], ["ok"])
            clock.return_value += 0.3
            self.assertTrue(self.status(b"\x85?").startswith("<Idle|"))
            self.read_until(lambda line: line == "ok")
            stopped = self.status()
            clock.return_value += 10
            self.assertEqual(self.status(), stopped)

    def test_nc_sender_probe_lift_dwell_and_slow_touch_have_distinct_durations(self):
        self.command("G53 G0 X60 Y60 Z-35")
        engine = self.session.engine
        engine.place_plate((1, 1), 10, 15, 6.35)
        engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.socket.sendall(b"G21 G91\nG38.2 Z-30 F200\nG0 Z4\nG4 P0.1\nG38.2 Z-5 F75\n?")
            self.read_until(lambda line: line.startswith("<Run|"))
            self.assertEqual(engine.motion.kind, "Probe")
            clock.return_value += engine.motion.duration + 0.001
            self.status()
            self.assertEqual(engine.motion.kind, "Move")
            self.assertAlmostEqual(engine.motion.duration, 0.146, places=3)
            clock.return_value += engine.motion.duration + 0.001
            self.status()
            self.assertEqual(engine.motion.kind, "Dwell")
            self.assertAlmostEqual(engine.motion.duration, 0.1)
            clock.return_value += 0.101
            self.status()
            self.assertEqual(engine.motion.kind, "Probe")
            self.assertAlmostEqual(engine.motion.duration, 3.202, places=3)
            clock.return_value += engine.motion.duration + 0.001
            self.read_until(lambda line: line == "[PRB:60.000,60.000,-40.000:1]")
            self.assertIn("MPos:60.000,60.000,-40.000", self.status())

    def test_automatic_status_reports_can_be_toggled_and_forced(self):
        with patch("simulator_session.monotonic", return_value=100) as clock:
            self.command("$481=50", "error:52")
            self.command("$481=100")
            self.assertIn("|AR|", self.status(b"\x87"))
            self.assertIn("|AR:100|", self.status(b"\x8c\x87"))
            self.socket.sendall(b"\x80\x05")
            clock.return_value = 100.101
            self.assertEqual(len(self.read_until(lambda line: line.startswith("<"))), 1)
            self.assertIn("|AR|", self.status(b"\x8c\x87"))
            self.assertTrue(self.status(b"\x05").startswith("<Idle|"))

    def test_extended_status_options_and_live_parser_query(self):
        self.command("$10=10239")
        self.status()
        self.read_until(lambda line: line.startswith("[GC:"))
        self.command("G20")
        self.status()
        self.assertIn(" G20 ", self.read_until(lambda line: line.startswith("[GC:"))[-1])
        self.command("G21")
        self.session.engine.set_playback_rate(1)
        with patch("simulator_session.monotonic", return_value=100):
            self.socket.sendall(b"G91 G1 X10 F600\n$G\n\x87")
            reports = self.read_until(lambda line: line.startswith("<Run|"))
            self.assertTrue(any(line.startswith("[GC:") for line in reports[:-1]))
            self.assertIn("|DTG:10.000,0.000,0.000|", reports[-1])
            self.assertIn("|FW:grblHAL|", reports[-1])

    def test_probe_miss_and_pre_trigger_are_distinct_alarms(self):
        self.command("G53 G0 X60 Y60 Z-35")
        self.session.engine.set_input(SimulatorInput.PROBE)
        self.assertIn("Pn:P", self.status())
        self.command("G91 G38.2 Z-10 F200", "ALARM:4")
        self.session.engine.set_input(SimulatorInput.PROBE, False)
        self.command("$X")
        report = self.command("G91 G38.2 Z-10 F200", "ALARM:5")
        self.assertIn("[PRB:60.000,60.000,-45.000:0]", report)


if __name__ == "__main__":
    unittest.main()
