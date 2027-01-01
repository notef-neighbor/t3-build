"""`video`: real MP4 files of a mechanism, a robot and a trajectory, read back with ffprobe.

Run with the engine Python:  python tests/test_video.py
"""

from __future__ import annotations

import json
import math
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import mcp_server  # noqa: E402
from open3dbuilds import physics, trajectory, video  # noqa: E402
from test_robot_e2e import ARM, HUMANOID  # noqa: E402

GEARS = (SCRIPTS.parent / "assets/examples/gears.py").read_text(encoding="utf-8")
LOOSE = '''
import cadquery as cq

def build(d):
    d.title = "Block"
    d.part("block", cq.Workplane("XY", origin=(0, 0, 10)).box(30, 20, 20), color="#ff2200")
'''
FFMPEG = shutil.which("ffmpeg") and shutil.which("ffprobe")


def tool(**arguments):
    answer = mcp_server._dispatch("t3build_video", arguments)
    return answer["isError"], answer["content"][0]["text"]


def probe(file):
    asked = ["ffprobe", "-v", "error", "-count_frames", "-show_entries",
             "stream=codec_name,pix_fmt,width,height,nb_read_frames,avg_frame_rate:format=duration", "-of", "json", str(file)]  # fmt: skip
    found = json.loads(subprocess.run(asked, capture_output=True, text=True, check=True).stdout)
    return found["streams"][0], float(found["format"]["duration"])


def pictures(file, width, height):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-i", str(file), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True, check=True)
    return np.frombuffer(raw.stdout, np.uint8).reshape(-1, height, width, 3).astype(int)


class Folder(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(prefix="o3d_test_")
        self.addCleanup(folder.cleanup)
        self.project = Path(folder.name).resolve() / "project"
        self.project.mkdir()

    def design(self, text):
        (self.project / "design.py").write_text(text, encoding="utf-8")


@unittest.skipUnless(FFMPEG, "needs ffmpeg and ffprobe")
class Films(Folder):
    def check(self, file, seconds, fps, width, height):
        self.assertEqual(file.read_bytes()[4:8], b"ftyp")
        self.assertLess(file.read_bytes().index(b"moov"), file.read_bytes().index(b"mdat"))  # plays while it loads
        stream, duration = probe(file)
        self.assertEqual((stream["codec_name"], stream["pix_fmt"], stream["width"], stream["height"]), ("h264", "yuv420p", width, height))
        self.assertEqual((int(stream["nb_read_frames"]), stream["avg_frame_rate"]), (round(seconds * fps), f"{fps}/1"))
        self.assertAlmostEqual(duration, seconds, delta=0.05)
        shown = pictures(file, width, height)
        self.assertGreater(np.abs(shown[len(shown) // 2] - shown[0]).max(), 60, "nothing moves")
        return shown

    def test_a_mechanism_turns(self):
        """Through the agent's tool, so with cli.py, the engine environment and the JSON answer in between."""
        self.design(GEARS)
        wrong, text = tool(project=str(self.project), seconds=2)
        self.assertFalse(wrong, text)
        told = json.loads(text)
        file = self.project / "simulation.mp4"
        self.assertEqual((told["ok"], told["output"], told["source"], told["mode"]), (True, str(file), "physics", "mechanism"))
        self.assertEqual((told["frames"], told["durationS"], told["size"], told["bytes"]), (60, 2.0, [960, 640], file.stat().st_size))
        self.assertIn(f"({file})", told["show"])
        print(f"gears: {told['bytes']} bytes")
        shown = self.check(file, 2, 30, 960, 640)
        first = shown[0]
        for name, near in (("orange", (255, 90, 40)), ("teal", (30, 150, 140))):  # the colors of the parts, not gray
            self.assertGreater((np.abs(first - near).max(axis=2) < 60).sum(), 2000, name)
        self.assertFalse(list(self.project.glob(".video-*")))

    def test_a_robot_replays_a_trajectory(self):
        self.design(HUMANOID)
        frames = [dict(t=k / 10, parts=dict(torso=dict(origin=[0, 0, 0], quat=[math.cos(k / 40), 0, 0, math.sin(k / 40)]),
                                            head=dict(origin=[0, 0, 10 * k])), markers=[dict(pos=[300, 0, 100 * k], radius=60, color="#ff0000")])
                  for k in range(16)]  # fmt: skip
        file = self.project.parent / "solver.json"
        file.write_text(json.dumps(dict(frames=frames)))
        trajectory.import_trajectory(self.project, file, source="solver")
        out = self.project.parent / "films/robot.mp4"
        told = video.export_video(self.project, out=out, fps=20, width=321, height=241, view="side")
        self.assertEqual((told["source"], told["solver"], told["size"], told["warnings"]), ("trajectory", "solver", [320, 240], []))
        print(f"robot trajectory: {told['bytes']} bytes")
        shown = self.check(out, 1.5, 20, 320, 240)
        red = [np.argwhere((p[..., 0] > 150) & (p[..., 1:].max(axis=2) < 90)).mean(axis=0) for p in (shown[0], shown[-1])]
        self.assertGreater(red[0][0] - red[1][0], 40)  # the marker rises
        # A longer film than the recording is refused quietly: it ends with the recording.
        told = video.export_video(self.project, out=out, seconds=9, fps=10, width=160, height=120)
        self.assertEqual(told["durationS"], 1.5)
        self.assertIn("only 1.50 s long", told["warnings"][0])
        self.design(HUMANOID.replace('"Humanoid"', '"Changed"'))
        self.assertIn("older version", video.export_video(self.project, out=out, seconds=0.2, width=160, height=120)["warnings"][0])

    def test_a_robot_simulated_here(self):
        self.design(HUMANOID)
        told = video.export_video(self.project, source="robot", seconds=3, width=320, height=240, view="orbit")
        self.assertEqual((told["source"], told["warnings"]), ("robot", []))
        self.assertTrue(0.5 < told["maxTiltDeg"] < 15, told)
        self.check(self.project / "simulation.mp4", 3, 30, 320, 240)
        self.assertFalse((self.project / "try_physics.json").exists())  # filming leaves the results of the project alone
        self.design(ARM)
        self.assertEqual(video.export_video(self.project, seconds=1, width=320, height=240, view="top")["mode"], "robot")

    def test_replays_the_last_run_of_this_version(self):
        self.design(GEARS)
        physics.simulate(self.project, mode="contact-trial", rpm=60, duration_s=0.5, probe_size_mm=[8.0], probe_positions_mm=[[0, 0, 60]])
        told = video.export_video(self.project, width=320, height=240)
        self.assertEqual((told["replayed"], told["mode"], told["durationS"]), ("try_physics.json", "contact-trial", 0.5))
        self.check(self.project / "simulation.mp4", 0.5, 30, 320, 240)
        self.design(GEARS + "\n# edited\n")
        self.assertNotIn("replayed", video.export_video(self.project, seconds=0.2, width=160, height=120))

    def test_loose_parts_drop(self):
        self.design(LOOSE)
        told = video.export_video(self.project, seconds=1, width=320, height=240, view="front")
        self.assertEqual(told["mode"], "free")
        self.check(self.project / "simulation.mp4", 1, 30, 320, 240)

    def test_a_failed_run_keeps_the_older_film(self):
        self.design(LOOSE)
        file = self.project / "simulation.mp4"
        file.write_bytes(b"older")
        with self.assertRaisesRegex(ValueError, "ffmpeg could not write the video"):
            with mock.patch.object(video, "find_ffmpeg", return_value=shutil.which("false")):
                video.export_video(self.project, seconds=0.2, width=160, height=120)
        self.assertEqual(file.read_bytes(), b"older")
        self.assertFalse(list(self.project.glob(".video-*")))


class Refusals(Folder):
    def test_unknown_and_wrong_arguments(self):
        wrong, text = tool(project=str(self.project), resolution="4k")
        self.assertTrue(wrong)
        self.assertEqual(text, "Unknown argument for t3build_video: resolution. "
                               "Accepted: project, source, out, seconds, fps, width, height, view")
        for given, said in ((dict(view="below"), "view"), (dict(source="camera"), "source"), (dict(fps="fast"), "fps")):
            wrong, text = tool(project=str(self.project), **given)
            self.assertTrue(wrong, given)
            self.assertIn(f"argument --{said}", text)

    def test_limits(self):
        self.design(LOOSE)
        for given, said in ((dict(fps=0), "fps must be 1 to 120"), (dict(seconds=1000), "seconds must be 0.1 to 120"),
                            (dict(width=10), "width must be 64"), (dict(out=self.project / "a.gif"), "must end in .mp4")):
            with self.assertRaisesRegex(ValueError, said):
                video.export_video(self.project, **given)

    @unittest.skipUnless(FFMPEG, "needs ffmpeg")
    def test_sources_that_are_not_there(self):
        self.design(LOOSE)
        for source, said in (("trajectory", "no external trajectory"), ("robot", "no robot")):
            with self.assertRaisesRegex(ValueError, said):
                video.export_video(self.project, source=source, seconds=0.2)

    def test_without_ffmpeg(self):
        """Says how to get it, before any simulation runs."""
        self.design("raise SystemExit('design.py ran')")
        with mock.patch.dict("os.environ", PATH=str(self.project)), mock.patch.object(video, "FFMPEG_PLACES", ()):
            with self.assertRaisesRegex(ValueError, r"ffmpeg is needed.*Install it with `(brew|winget|sudo apt) install ffmpeg`"):
                video.export_video(self.project)


if __name__ == "__main__":
    unittest.main()
