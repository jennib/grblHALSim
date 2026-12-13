from functools import partial
import json
from pathlib import Path
import socket
from tempfile import TemporaryDirectory
from time import monotonic, sleep
import unittest
from unittest.mock import patch

try:
    import tkinter as tk
    from tkinter.font import Font
except ImportError:
    tk = None

from simulator_session import SimulatorSession


@unittest.skipIf(tk is None, "Tkinter is unavailable")
class DesktopTests(unittest.TestCase):
    def setUp(self):
        from app import SimulatorApp

        directory = Path(self.enterContext(TemporaryDirectory()))
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            self.port = reservation.getsockname()[1]
        self.settings_path = directory / "desktop.json"
        self.settings_path.write_text(json.dumps({"port": self.port}), encoding="utf-8")
        self.enterContext(patch.multiple("app", SETTINGS=self.settings_path,
                                         SimulatorSession=partial(SimulatorSession, data_dir=directory, host="127.0.0.1")))
        try:
            self.root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(str(error))
        self.root.withdraw()
        self.root.attributes("-alpha", 0)
        self.app = SimulatorApp(self.root)
        self.addCleanup(self.app.close)

    def wait_for(self, condition):
        deadline = monotonic() + 4
        while monotonic() < deadline:
            self.root.update()
            if condition():
                return
            sleep(0.01)
        self.fail("The desktop did not display the expected controller state.")

    def test_activity_remains_visible_at_minimum_window_size(self):
        self.root.geometry("x".join(map(str, self.root.minsize())))
        self.root.deiconify()
        self.root.update()
        console = self.app.console
        line_height = Font(root=self.root, font=console.cget("font")).metrics("linespace")
        self.assertTrue(console.winfo_ismapped())
        self.assertGreaterEqual(console.winfo_height(), 8 * line_height)
        self.assertLessEqual(console.winfo_rooty() + console.winfo_height(),
                             self.root.winfo_rooty() + self.root.winfo_height())

    def test_launch_starts_the_saved_port_and_stop_leaves_it_stopped(self):
        self.assertEqual(self.app.status.cget("text"), "Listening")
        self.assertEqual(self.app.session.port, self.port)
        self.assertEqual(self.app.session.engine.playback_rate, 1)
        with socket.create_connection(("127.0.0.1", self.port), timeout=1) as client:
            self.wait_for(lambda: self.app.status.cget("text") == "Connected")
            self.assertTrue(client.recv(1024).startswith(b"GrblHAL"))
            self.app.action.invoke()
            self.root.update()
            self.assertIsNone(self.app.session)
            self.assertEqual(self.app.status.cget("text"), "Stopped")
            self.assertEqual(self.app.port_entry.cget("state"), "normal")

    def test_sender_motion_updates_readout_and_live_limit_indicator(self):
        self.app.playback.set(12)
        self.app.update_playback("12")
        self.assertEqual(self.app.session.engine.playback_rate, 12)
        self.assertEqual(self.app.playback_label.get(), "12×")
        settings = json.loads(self.settings_path.read_text(encoding="utf-8"))
        self.assertEqual(settings["playback_rate"], 12)
        client = self.enterContext(socket.create_connection(("127.0.0.1", self.port), timeout=1))
        client.sendall(b"G53 G0 X60 Y60 Z-35\nG10 L2 P2 X10 Y20 Z-5\nG55\n")
        self.wait_for(lambda: self.app.work_label.cget("text") == "Work · G55")
        self.assertEqual([variable.get() for variable in self.app.coordinates[0]],
                         ["60.000", "60.000", "-35.000"])
        self.assertEqual([variable.get() for variable in self.app.coordinates[1]],
                         ["50.000", "40.000", "-30.000"])

        client.sendall(b"G53 G0 X0\n")
        self.wait_for(lambda: self.app.limit_summary.cget("text") == "Triggered: X")
        lamp, dot = self.app.lamps[0]
        self.assertEqual(lamp.itemcget(dot, "fill"), self.app.limit_summary.cget("fg"))
        activity = self.app.console.get("1.0", "end")
        self.assertIn("G53 G0 X0", activity)
        self.assertIn("ALARM:1", activity)

    def test_overtravel_sends_collision_alarm_and_locks_sender(self):
        self.app.playback.set(12)
        self.app.update_playback("12")
        engine = self.app.session.engine
        engine.settings[20] = engine.settings[21] = 0
        high_y = engine.bounds()[1][1]
        client = self.enterContext(socket.create_connection(("127.0.0.1", self.port), timeout=1))
        client.setblocking(False)
        received = bytearray()

        def received_line(fragment):
            try:
                received.extend(client.recv(4096))
            except BlockingIOError:
                pass
            return fragment in received

        client.sendall(f"G53 G0 Y{high_y + 50:g}\n".encode("ascii"))
        self.wait_for(lambda: received_line(b"ALARM:1\r\n"))
        self.assertIsNone(engine.motion)
        self.assertAlmostEqual(engine.position[1], high_y)

        client.sendall(b"?G53 G0 Y0\n")
        self.wait_for(lambda: received_line(b"error:9\r\n"))
        self.assertIn(b"<Alarm", received)

    def test_spoilboard_placement_uses_machine_z_and_saves_the_offset(self):
        engine = self.app.session.engine
        self.app.plate_reference.set("Spoilboard")
        self.assertEqual(self.app.spoilboard_entry.cget("state"), "normal")
        self.app.place_plate_button.invoke()
        self.assertEqual(engine.plate.lower[2], engine.bounds()[2][0])

        self.app.spoilboard_z.set("-100")
        self.app.plate_offset.set("20")
        self.app.place_plate_button.invoke()
        self.assertEqual(engine.plate.lower[2], -80)
        self.assertEqual(engine.plate.upper[2], -65)
        self.assertEqual(self.app.plate_status.cget("text"), "Top Z -65.000 mm")
        settings = json.loads(self.settings_path.read_text(encoding="utf-8"))
        self.assertEqual(settings["plate_reference"], "Spoilboard")
        self.assertEqual(settings["spoilboard_z"], "-100")
        self.assertEqual(settings["plate_offset"], 20)

        plate = engine.plate
        self.app.plate_offset.set("200")
        self.app.place_plate_button.invoke()
        self.assertIs(engine.plate, plate)
        self.assertIn("plate top must be within Z travel", self.app.console.get("1.0", "end"))
