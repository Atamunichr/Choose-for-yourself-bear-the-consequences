"""Contract tests for run.sh. No real ROS processes, drivers or network."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import types
import unittest
from unittest.mock import MagicMock, patch


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = (ROOT / "run.sh").read_text(encoding="utf-8")
BASH = os.environ.get("LK_TEST_BASH") or shutil.which("bash")
if os.name == "nt" and not os.environ.get("LK_TEST_BASH"):
    BASH = next((str(p) for p in (
        Path(r"D:\Development\GitTools\Git\bin\bash.exe"),
        Path(r"C:\Program Files\Git\bin\bash.exe"),
    ) if p.is_file()), None)


@unittest.skipUnless(BASH, "Bash unavailable, set LK_TEST_BASH")
class ShellTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(prefix="lk test ")
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        self.src = self.base / "pkg space"
        self.src.mkdir()
        shutil.copyfile(ROOT / "run.sh", self.src / "run.sh")
        for name in ("setup.py", "setup.cfg", "package.xml", "resource/lk_lidar_v2",
                     *("lk_lidar_v2/" + n for n in
                       ("viewer.html", "__init__.py", "offline.py", "node.py",
                        "core.py", "calibration.py", "stream.py"))):
            file = self.src / name
            file.parent.mkdir(exist_ok=True)
            file.touch()
        self.init = self.base / "home/init_env.sh"
        self.install = self.base / "home/lk_lidar_v2_ws/install"
        self.install.mkdir(parents=True)
        (self.install / "local_setup.bash").touch()
        self.init.write_bytes(b"export ROS_DISTRO=humble\r\n")
        (self.base / "bin").mkdir()
        for name in ("ros2", "colcon", "python3"):
            tool = self.base / "bin" / name
            tool.write_text(r'''#!/usr/bin/env bash
if [[ "$1 $2" == 'pkg prefix' ]]; then
    echo "$HOME/lk_lidar_v2_ws/install/lk_lidar_v2"
    exit
fi
if [[ "$1 $2" == 'topic type' ]]; then
    echo "$FAKE_SCAN_TYPE"
    exit
fi
printf '%s %s %s %s\n' "$PWD" "${0##*/}" "${ROS_DOMAIN_ID:-0}" "${ROS_LOCALHOST_ONLY:-0}"
printf '<%s>\n' "$@"
if [[ "$1 $2 $3" == 'bag play --help' ]]; then
    echo '--topics --remap --delay'
fi
''', encoding="utf-8", newline="\n")
            tool.chmod(0o755)

    def invoke(self, *args, fail=False, **env):
        base_env = {k: v for k, v in os.environ.items()
                    if not k.startswith(("LK_", "ROS_", "BASH_ENV"))}
        result = subprocess.run(
            [BASH, "-c", 'export HOME="$PWD/home" PATH="$PWD/bin:/usr/bin:/bin"; '
             'exec bash "pkg space/run.sh" "$@"', "test", *args],
            env={**base_env, **env}, cwd=self.base, timeout=15,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            encoding="utf-8", errors="replace")
        self.assertEqual(result.returncode != 0, fail, result.stdout)
        return result.stdout

    def test_crlf_and_workspace(self):
        self.assertIn("检查通过", self.invoke("check"))
        log = self.invoke("build")
        self.assertIn("/home/lk_lidar_v2_ws colcon", log)
        self.assertIn("/pkg space>\n<--packages-select>\n<lk_lidar_v2>", log)
        self.assertEqual(self.init.read_bytes(), b"export ROS_DISTRO=humble\r\n")

    def test_check_rejects_incomplete_sources(self):
        for name in ("core.py", "calibration.py", "stream.py"):
            with self.subTest(name=name):
                file = self.src / "lk_lidar_v2" / name
                file.unlink()
                self.assertIn(name, self.invoke("check", fail=True))
                file.touch()

    def test_probe_checks_type_and_waits_for_header(self):
        self.invoke("probe", FAKE_SCAN_TYPE="std_msgs/msg/String", fail=True)
        info = self.invoke("probe", FAKE_SCAN_TYPE="sensor_msgs/msg/LaserScan")
        self.assertIn("<info>\n<-v>\n</scan_raw>", info)
        self.assertIn("<best_effort>\n<--field>\n<header>", info)

    def test_inspect_from_source_only(self):
        for mode in ("preflight", "monitor"):
            out = self.invoke(mode)
            self.assertIn("<lk_lidar_v2.inspect_ros>\n<" + mode + ">", out)
            self.assertNotIn("ros2 run", out)

    def test_start_and_listen(self):
        out = self.invoke("start", LK_YAW_DEG="-90", LK_SCAN_TOPIC="/lidar/scan")
        for arg in ("yaw_deg:=-90.0", "max_age_ms:=1000", "timeout_ms:=500",
                    "replay:=false", "/scan_raw:=/lidar/scan"):
            self.assertIn(f"<{arg}>", out)
        self.assertIn("</patrol/sectors>\n<std_msgs/msg/String>\n<--full-length>",
                      self.invoke("listen"))
        self.invoke("start", LK_SCAN_TOPIC="/scan bad", fail=True)
        self.invoke("start", LK_TIMEOUT_MS="1.5", fail=True)

    def test_record_and_domain_guards(self):
        self.assertIn("/bag one>\n</scan_raw>\n</patrol/sectors>",
                      self.invoke("record", "bag one"))
        (self.base / "bag one").mkdir()
        self.invoke("record", "bag one", fail=True)
        self.invoke("replay", "bag one", LK_REPLAY_DOMAIN="67", fail=True)
        (self.base / "bag one/metadata.yaml").touch()
        for value in ("", "0", "8", "bad"):
            self.invoke("replay", "bag one", LK_REPLAY_DOMAIN=value,
                        ROS_DOMAIN_ID="008", fail=True)
        out = self.invoke("replay", "bag one", LK_REPLAY_DOMAIN="67")
        self.assertIn("python3 67 1", out)
        self.assertIn("/bag one>\n</scan_raw>", out)
        out = self.invoke("listen-replay", LK_REPLAY_DOMAIN="67")
        self.assertIn("ros2 67 1", out)
        self.assertIn("</lk_replay/sectors>\n<std_msgs/msg/String>\n<--full-length>", out)


class ReplayTests(unittest.TestCase):
    def play(self, *, occupied=False, msg_type="sensor_msgs/msg/LaserScan"):
        code = SCRIPT.split("<<'PY'\n", 1)[1].split("\nPY\n", 1)[0]
        metadata = {"rosbag2_bagfile_information": {"topics_with_message_count": [
            {"topic_metadata": {"name": "/scan_raw", "type": msg_type}, "message_count": 3},
            {"topic_metadata": {"name": "/other", "type": "std_msgs/msg/String"},
             "message_count": 1}]}}
        ros = MagicMock()
        probe = ros.create_node.return_value
        probe.get_node_names.return_value = ["busy"] if occupied else []
        worker, player = MagicMock(), MagicMock()
        worker.poll.return_value = None
        player.poll.return_value = player.returncode = 0
        with (patch.dict(sys.modules, rclpy=ros, yaml=types.SimpleNamespace(safe_load=json.loads)),
              patch.object(sys, "argv", ["-", "/bag one", "/scan_raw", "sectors", "--ros-args"]),
              patch.object(Path, "read_text", return_value=json.dumps(metadata)),
              patch("signal.signal"), patch("time.monotonic", side_effect=range(100)),
              patch("subprocess.Popen", side_effect=[worker, player]) as spawn,
              self.assertRaises(SystemExit) as error):
            exec(compile(code, "run.sh:replay", "exec"), {})
        if occupied or msg_type != "sensor_msgs/msg/LaserScan":
            self.assertNotEqual(error.exception.code, 0)
            spawn.assert_not_called()
        else:
            self.assertEqual(error.exception.code, 0)
            self.assertEqual(spawn.call_args_list[0].args[0],
                             ["sectors", "--ros-args", "-p", "replay:=true"])
            self.assertEqual(spawn.call_args_list[1].args[0],
                             ["ros2", "bag", "play", "/bag one", "--topics", "/scan_raw",
                              "--remap", "/scan_raw:=/lk_replay/raw", "--delay", "3"])
            worker.terminate.assert_called_once()
            player.terminate.assert_not_called()

    def test_filter_and_cleanup(self):
        self.play()

    def test_reject_busy_domain_and_wrong_type(self):
        self.play(occupied=True)
        self.play(msg_type="std_msgs/msg/String")
