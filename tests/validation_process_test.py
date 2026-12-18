"""Windows process-tree/file-handle failures and validation exclusion."""
import ctypes
from ctypes import wintypes
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from validation.processes import ManagedProcess, validation_session


def wait_for(predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.02)
    raise AssertionError("Fixture did not reach its expected state")


def fixture(role, directory, mode="wait"):
    directory = Path(directory)
    if role == "leaf":
        kernel = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
                                     wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
        kernel.CreateFileW.restype = wintypes.HANDLE
        # Share mode zero: readers cannot open this file until the leaf exits.
        handle = kernel.CreateFileW(str(directory / "locked.csv"), 0x40000000, 0, None, 2, 0x80, None)
        if handle == ctypes.c_void_p(-1).value:
            raise ctypes.WinError(ctypes.get_last_error())
        (directory / "leaf.json").write_text(json.dumps({"pid": os.getpid()}))
        time.sleep(120)
    elif role == "root":
        subprocess.Popen([sys.executable, __file__, "--fixture", "leaf", str(directory)])
        wait_for(lambda: (directory / "leaf.json").exists())
        (directory / "root.json").write_text(json.dumps({"pid": os.getpid()}))
        if mode != "exit":
            time.sleep(120)
    elif role == "owner":
        with ManagedProcess([sys.executable, __file__, "--fixture", "root", str(directory)]) as process:
            wait_for(lambda: (directory / "root.json").exists())
            (directory / "owner.json").write_text(json.dumps({"bootstrap_pid": process.pid}))
            os._exit(31)  # No Python finally/context cleanup; kernel must close the job.


@unittest.skipUnless(os.name == "nt", "Windows Job Object/file-sharing tests")
class WindowsProcessTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="uvd-process-")
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)

    def command(self, mode="wait"):
        return [sys.executable, __file__, "--fixture", "root", self.directory, mode]

    def ready(self):
        wait_for(lambda: (self.directory / "root.json").exists())
        with self.assertRaises(PermissionError):
            (self.directory / "locked.csv").read_bytes()

    def closed(self, abrupt=False):
        def readable():
            try:
                (self.directory / "locked.csv").read_bytes()
                return True
            except PermissionError:
                return False
        if abrupt:
            wait_for(readable)  # Kernel cleanup after os._exit has no waiting owner.
        else:
            self.assertTrue(readable(), "ManagedProcess returned before the file was closed")
        # Renaming also checks that no outstanding file handle survived cleanup.
        (self.directory / "locked.csv").rename(self.directory / "closed.csv")

    def test_normal_context_exit_closes_descendant_file(self):
        with ManagedProcess(self.command()) as process:
            self.ready()
        self.closed()
        self.assertEqual(process.cleanup["active_after_cleanup"], 0)
        self.assertGreaterEqual(process.cleanup["active_before_termination"], 1)

    def test_root_exits_before_descendant(self):
        with ManagedProcess(self.command("exit")) as process:
            self.assertEqual(process.wait(timeout=10), 0)
            self.ready()
        self.closed()

    def test_timeout_closes_descendant_file(self):
        with self.assertRaises(subprocess.TimeoutExpired):
            with ManagedProcess(self.command()) as process:
                self.ready()
                process.wait(timeout=.05)
        self.closed()

    def test_exception_keeps_unrelated_process_alive(self):
        with ManagedProcess([sys.executable, "-c", "import time; time.sleep(120)"]) as unrelated:
            with self.assertRaisesRegex(RuntimeError, "injected"):
                with ManagedProcess(self.command()):
                    self.ready()
                    raise RuntimeError("injected validation failure")
            self.closed()
            self.assertIsNone(unrelated.poll())

    def test_keyboard_interrupt_closes_descendant_file(self):
        with self.assertRaises(KeyboardInterrupt):
            with ManagedProcess(self.command()):
                self.ready()
                raise KeyboardInterrupt()
        self.closed()

    def test_abrupt_validator_exit_closes_job(self):
        result = subprocess.run([sys.executable, __file__, "--fixture", "owner", self.directory], timeout=15)
        self.assertEqual(result.returncode, 31)
        self.closed(abrupt=True)


class SessionTests(unittest.TestCase):
    def test_worktrees_share_lock_and_release_after_exception(self):
        with tempfile.TemporaryDirectory(prefix="uvd-session-") as directory:
            repository = Path(directory) / "repo"
            linked = Path(directory) / "linked"
            subprocess.run(["git", "init", "-q", repository], check=True)
            subprocess.run(["git", "-C", repository, "-c", "user.name=Validation", "-c",
                            "user.email=validation@localhost", "commit", "--allow-empty", "-qm", "fixture"], check=True)
            subprocess.run(["git", "-C", repository, "worktree", "add", "--detach", "-q", linked], check=True)
            code = "from validation.processes import validation_session; import sys;\nwith validation_session(sys.argv[1]): print('acquired')"
            with self.assertRaisesRegex(RuntimeError, "injected"):
                with validation_session(repository):
                    blocked = subprocess.run([sys.executable, "-c", code, linked], cwd=ROOT, text=True, capture_output=True)
                    self.assertNotEqual(blocked.returncode, 0)
                    self.assertIn("Another Otter validation is active", blocked.stderr)
                    raise RuntimeError("injected")
            released = subprocess.run([sys.executable, "-c", code, linked], cwd=ROOT, text=True, capture_output=True)
            self.assertEqual(released.returncode, 0, released.stderr)


class SurfaceFailureTests(unittest.TestCase):
    def test_failed_clock_measurement_is_saved_without_relaxing_limit(self):
        from validation.otter_waves import surface_summary
        from validation.water_surface_report import TERMS, term_key
        keys = ("game_time_s", "plant_time_s", "signed_error_m", "water_minus_physics_s",
                "attenuation", "depth_m", "mean_up_m", "physics_mean_up_m", "boat_up_m",
                "roll_deg", "pitch_deg", "raw_cpu_residual_m", "corrected_physics_wave_time_s",
                "alignment_enabled", "water_minus_original_s", "residual_clock_s",
                "measured_offset_s", "applied_offset_s", "raw_original_error_m",
                "raw_corrected_error_m", "uncorrected_full_error_m", "core_north_m",
                "tangent_north_m", "core_east_m", "tangent_east_m", "boat_world_up_m",
                "valid", *(term_key(term) for term in TERMS))
        with tempfile.TemporaryDirectory(prefix="uvd-clock-failure-") as directory:
            path = Path(directory) / "surface.csv"
            saved = Path(directory) / "surface-result.json"
            with path.open("w", newline="") as file:
                writer = csv.DictWriter(file, fieldnames=keys)
                writer.writeheader()
                for step in range(301):
                    t = step / 10
                    row = dict.fromkeys(keys, 0)
                    row.update(game_time_s=t, plant_time_s=t, corrected_physics_wave_time_s=t,
                               alignment_enabled=1, valid=1, attenuation=1, residual_clock_s=.171,
                               water_minus_original_s=.171, water_minus_physics_s=.171)
                    writer.writerow(row)
            original = path.read_bytes()
            with self.assertRaisesRegex(ValueError, "Aligned steady clock RMS"):
                surface_summary(path, 30, saved)
            summary = json.loads(saved.read_text())
            self.assertFalse(summary["passed"])
            self.assertAlmostEqual(summary["clock_residual_rms_s"], .171)
            self.assertEqual(summary["steady_window_s"], [5, 30])
            self.assertEqual(len(summary["startup_clock_windows"]), 6)
            self.assertEqual(path.read_bytes(), original)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--fixture"]:
        fixture(*sys.argv[2:])
    else:
        unittest.main(verbosity=2)
