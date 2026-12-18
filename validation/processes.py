"""Owned validation process trees and a cross-worktree validation lock.

Windows children first run this file as a bootstrap. It joins the parent's
unnamed kill-on-close job BEFORE launching the requested command, then closes
its inherited job handle. The validator is the sole job-handle owner whenever
the requested command is running. No process names or unrelated PIDs are used.
"""

from contextlib import contextmanager
import ctypes
from ctypes import wintypes
import hashlib
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def _windows():
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    signatures = {
        "CreateJobObjectW": ([ctypes.c_void_p, wintypes.LPCWSTR], wintypes.HANDLE),
        "SetInformationJobObject": ([wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD], wintypes.BOOL),
        "QueryInformationJobObject": ([wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD, ctypes.c_void_p], wintypes.BOOL),
        "AssignProcessToJobObject": ([wintypes.HANDLE, wintypes.HANDLE], wintypes.BOOL),
        "TerminateJobObject": ([wintypes.HANDLE, wintypes.UINT], wintypes.BOOL),
        "OpenProcess": ([wintypes.DWORD, wintypes.BOOL, wintypes.DWORD], wintypes.HANDLE),
        "IsProcessInJob": ([wintypes.HANDLE, wintypes.HANDLE, ctypes.POINTER(wintypes.BOOL)], wintypes.BOOL),
        "GetCurrentProcess": ([], wintypes.HANDLE),
        "CloseHandle": ([wintypes.HANDLE], wintypes.BOOL),
        "CreateMutexW": ([ctypes.c_void_p, wintypes.BOOL, wintypes.LPCWSTR], wintypes.HANDLE),
        "WaitForSingleObject": ([wintypes.HANDLE, wintypes.DWORD], wintypes.DWORD),
        "ReleaseMutex": ([wintypes.HANDLE], wintypes.BOOL),
    }
    for name, (args, result) in signatures.items():
        function = getattr(kernel, name)
        function.argtypes, function.restype = args, result
    return kernel


def _check(result):
    if not result:
        raise ctypes.WinError(ctypes.get_last_error())
    return result


class _BasicLimits(ctypes.Structure):
    _fields_ = [("process_time", ctypes.c_int64), ("job_time", ctypes.c_int64),
                ("flags", wintypes.DWORD), ("minimum_working_set", ctypes.c_size_t),
                ("maximum_working_set", ctypes.c_size_t), ("active_limit", wintypes.DWORD),
                ("affinity", ctypes.c_size_t), ("priority", wintypes.DWORD),
                ("scheduling", wintypes.DWORD)]


class _ExtendedLimits(ctypes.Structure):
    _fields_ = [("basic", _BasicLimits), ("io", ctypes.c_uint64 * 6),
                ("process_memory", ctypes.c_size_t), ("job_memory", ctypes.c_size_t),
                ("peak_process_memory", ctypes.c_size_t), ("peak_job_memory", ctypes.c_size_t)]


class _Accounting(ctypes.Structure):
    _fields_ = [("times", ctypes.c_int64 * 4), ("page_faults", wintypes.DWORD),
                ("total_processes", wintypes.DWORD), ("active_processes", wintypes.DWORD),
                ("terminated_processes", wintypes.DWORD)]


class ManagedProcess:
    """Popen-like context; exit kills and waits for the entire owned tree."""

    def __init__(self, command, **kwargs):
        self.command = list(map(str, command))
        self.kwargs = kwargs
        self.process = None
        self.job = None
        self.cleanup = {}

    def __enter__(self):
        try:
            if os.name == "nt":
                self.kernel = _windows()
                self.job = _check(self.kernel.CreateJobObjectW(None, None))
                limits = _ExtendedLimits()
                limits.basic.flags = 0x2000  # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
                _check(self.kernel.SetInformationJobObject(self.job, 9, ctypes.byref(limits), ctypes.sizeof(limits)))
                startup = subprocess.STARTUPINFO()
                startup.lpAttributeList = {"handle_list": [self.job]}
                os.set_handle_inheritable(self.job, True)
                try:
                    self.process = subprocess.Popen(
                        [sys.executable, str(Path(__file__).resolve()), "--job-child", str(self.job), *self.command],
                        startupinfo=startup, close_fds=True, **self.kwargs)
                finally:
                    os.set_handle_inheritable(self.job, False)
            else:
                self.process = subprocess.Popen(self.command, start_new_session=True, **self.kwargs)
            return self
        except BaseException:
            self.__exit__(*sys.exc_info())
            raise

    @property
    def pid(self):
        return self.process.pid

    @property
    def returncode(self):
        return self.process.returncode

    def poll(self):
        return self.process.poll()

    def wait(self, timeout=None):
        return self.process.wait(timeout=timeout)

    def _active(self):
        accounting = _Accounting()
        _check(self.kernel.QueryInformationJobObject(self.job, 1, ctypes.byref(accounting), ctypes.sizeof(accounting), None))
        return accounting.active_processes

    def _process_handles(self):
        # Keep kernel process objects alive across termination. Job accounting
        # can reach zero before process rundown has closed every file handle.
        capacity = 64
        while True:
            class ProcessIds(ctypes.Structure):
                _fields_ = [("assigned", wintypes.DWORD), ("count", wintypes.DWORD),
                            ("pids", ctypes.c_size_t * capacity)]
            ids = ProcessIds()
            if self.kernel.QueryInformationJobObject(self.job, 3, ctypes.byref(ids), ctypes.sizeof(ids), None):
                break
            error = ctypes.get_last_error()
            if error != 234:  # ERROR_MORE_DATA
                raise ctypes.WinError(error)
            capacity = max(capacity * 2, ids.assigned)
        handles = []
        try:
            for pid in ids.pids[:ids.count]:
                handle = self.kernel.OpenProcess(0x100000 | 0x1000, False, pid)  # SYNCHRONIZE | QUERY_LIMITED_INFORMATION
                if not handle:
                    error = ctypes.get_last_error()
                    if error == 87:  # Already exited before OpenProcess.
                        continue
                    raise ctypes.WinError(error)
                in_job = wintypes.BOOL()
                try:
                    _check(self.kernel.IsProcessInJob(handle, self.job, ctypes.byref(in_job)))
                except BaseException:
                    self.kernel.CloseHandle(handle)
                    raise
                if in_job.value:
                    handles.append((pid, handle))
                else:
                    self.kernel.CloseHandle(handle)  # PID reused outside our job.
            return handles
        except BaseException:
            for _, handle in handles:
                self.kernel.CloseHandle(handle)
            raise

    def __exit__(self, exc_type, exc, traceback):
        handles = []
        try:
            if self.process is not None:
                if os.name == "nt":
                    # Reap the bootstrap first, so it cannot assign itself or
                    # start a new command after the job has been drained.
                    if self.poll() is None:
                        self.process.kill()
                    self.wait(timeout=10)
                else:
                    try:
                        os.killpg(self.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    self.wait(timeout=10)
            if self.job is not None:
                handles = self._process_handles()
                active_before = self._active()
                _check(self.kernel.TerminateJobObject(self.job, 1))
                deadline = time.monotonic() + 30
                for pid, handle in handles:
                    result = self.kernel.WaitForSingleObject(handle, max(0, int((deadline - time.monotonic()) * 1000)))
                    if result != 0:
                        raise RuntimeError(f"Owned process {pid} did not signal exit; refusing to read outputs")
                while self._active():
                    if time.monotonic() >= deadline:
                        raise RuntimeError("Owned Windows job did not drain; refusing to read outputs")
                    time.sleep(.01)
                self.cleanup = {"policy": "Windows kill-on-close job", "active_before_termination": active_before,
                                "active_after_cleanup": 0, "waited_process_pids": [pid for pid, _ in handles],
                                "bootstrap_pid": self.process.pid if self.process else None}
            else:
                self.cleanup = {"policy": "POSIX process group", "root_pid": self.process.pid if self.process else None}
        finally:
            for _, handle in handles:
                self.kernel.CloseHandle(handle)
            if self.job is not None:
                self.kernel.CloseHandle(self.job)
                self.job = None
        return False


@contextmanager
def validation_session(root):
    """Fail fast if either Otter entrypoint owns this repository's run lock.

    Git's common directory gives linked worktrees the same key. This does not
    lock arbitrary external CTest/build/editor invocations.
    """
    common = subprocess.check_output(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"], cwd=root, text=True).strip()
    key = hashlib.sha256(os.path.normcase(str(Path(common).resolve())).encode()).hexdigest()[:24]
    if os.name == "nt":
        kernel = _windows()
        mutex = _check(kernel.CreateMutexW(None, False, "Local\\UvdOtterValidation_" + key))
        acquired = False
        try:
            result = kernel.WaitForSingleObject(mutex, 0)
            if result == 258:  # WAIT_TIMEOUT
                raise RuntimeError("Another Otter validation is active in this repository/worktree family")
            if result not in (0, 0x80):  # WAIT_OBJECT_0 or WAIT_ABANDONED
                raise ctypes.WinError(ctypes.get_last_error())
            acquired = True
            yield
        finally:
            if acquired:
                kernel.ReleaseMutex(mutex)
            kernel.CloseHandle(mutex)
    else:
        import fcntl
        with (Path(tempfile.gettempdir()) / ("uvd-otter-validation-" + key + ".lock")).open("a") as file:
            try:
                fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError("Another Otter validation is active in this repository/worktree family") from None
            yield


def _job_child():
    kernel = _windows()
    handle = int(sys.argv[2])
    try:
        _check(kernel.AssignProcessToJobObject(handle, kernel.GetCurrentProcess()))
    finally:
        # If the validator already died, closing the LAST handle kills this
        # bootstrap here, before it can launch the requested command.
        _check(kernel.CloseHandle(handle))
    return subprocess.call(sys.argv[3:])


if __name__ == "__main__":
    if os.name != "nt" or sys.argv[1:2] != ["--job-child"]:
        raise SystemExit("Internal validation process bootstrap")
    raise SystemExit(_job_child())
