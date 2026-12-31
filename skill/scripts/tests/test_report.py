"""The issue report: what it removes, what it collects, and when it may reach GitHub. gh is always faked.

Run with any Python from 3.9:  python tests/test_report.py
"""

import contextlib
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock
from urllib.parse import parse_qs, quote, urlsplit

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

import cli  # noqa: E402
from open3dbuilds import doctor, environment, live, report  # noqa: E402

HEALTH = {
    "ok": False, "coreReady": True, "electronicsReady": False, "missing": ["sculta"], "coreMissing": [], "optionalMissing": ["sculta"],
    "enginePython": "/Users/alice/engine/python", "checks": {"pcb_gen": {"version": "9.8.7", "binary": "/Users/alice/bin/t3-pcb"}},
}  # fmt: skip
SECRETS = ("ghp_1234567890abcdef", "sk-abcdef1234567890", "AIzaSyABCDEF1234567890", "secret123")


class Base(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.project = self.root / "secret-gadget"
        self.project.mkdir()
        for patch in (
            mock.patch.object(doctor, "doctor", return_value=HEALTH),
            mock.patch.object(environment, "ready", return_value="/python"),
            mock.patch.dict("os.environ", {"OPEN3DBUILDS_CACHE": str(self.root / "cache")}),
        ):
            patch.start()
            self.addCleanup(patch.stop)

    def draft(self, project=None, **more):
        return report.draft_report(project, **{"title": "Gears slip", "summary": "They stand still", **more})


class Sanitize(unittest.TestCase):
    def test_paths_and_credentials(self):
        text = (
            "/Users/alice/secret/proj /home/bob/x C:\\Users\\carol\\y c:\\\\users\\\\dave\\\\z ghp_1234567890abcdef gho_1234567890abcdef "
            "github_pat_1234567890abcdef sk-abcdef1234567890 AIzaSyABCDEF1234567890 Authorization: Bearer secret123\n"
            "api_key = secret123 TOKEN=secret123 \"token\": \"secret123 secret123\" x=\\\"password\\\": \\\"secret123\\\" "
            "https://alice:secret123@example.com/simple"
        )
        clean = report.sanitize_text(text)
        for leak in ("alice", "bob", "carol", "dave", "1234567890", "secret123"):
            self.assertNotIn(leak, clean)
        self.assertIn("~/secret/proj ~/x ~\\y", clean)
        self.assertIn("Authorization: Bearer <REDACTED>", clean)
        self.assertEqual(report.sanitize_text(clean), clean)

    def test_ordinary_words_stay(self):
        for text in ("desk-organizer-tray and risk-assessment-notes", "max_tokens is 5", "a/b.c ratio 1.5", "the .live folder"):
            self.assertEqual(report.sanitize_text(text, Path(".")), text)

    def test_project_and_home_in_every_spelling(self):
        with tempfile.TemporaryDirectory() as folder:
            home = Path(folder).resolve() / "al"
            project = home / "work" / "gadget"
            project.mkdir(parents=True)
            plain = str(project).replace("/private/", "/", 1) if str(project).startswith("/private/") else str(project)
            with mock.patch.object(Path, "home", return_value=home):
                clean = lambda text: report.sanitize_text(text, project)  # noqa: E731
                for name in (str(project), plain, "/private" + plain, "~/work/gadget"):
                    self.assertEqual(clean(f"{name}/design.py in {name}."), "<project>/design.py in <project>.")
                self.assertEqual(clean(f"{home}/x"), "~/x")
                self.assertEqual(clean(f"{home}ice/x"), f"{home}ice/x")  # another folder, not "~ice"


class Draft(Base):
    def setUp(self):
        super().setUp()
        for name in ("run", "Popen"):
            patch = mock.patch.object(report.subprocess, name, side_effect=AssertionError("a draft started a program"))
            patch.start()
            self.addCleanup(patch.stop)
        patch = mock.patch("urllib.request.urlopen", side_effect=AssertionError("a draft used the network"))
        patch.start()
        self.addCleanup(patch.stop)

    def fill(self):
        session = live.Live(self.project)
        session.create()
        session.emit("run.start", run="a", kind="step")
        message = f'missing {self.project.resolve()}/x.step, token="secret123"'
        session.emit("run.end", run="a", ok=False, error={"type": "ValueError", "message": message, "line": 4, "source": "private_line()"})
        session.emit("run.start", run="b", kind="step")
        session.emit("run.end", run="b", ok=True)
        (self.project / "try_physics.json").write_text(json.dumps({
            "mode": "mechanism", "revision": "r1", "stable": False, "warnings": ["Coupling error 0.2"], "title": "private title",
            "scope": {"notEvaluated": ["slip"], "trajectoryMm": [[77777]]}, "frames": [{"t": 88888}],
        }), encoding="utf-8")  # fmt: skip
        (self.project / "design.py").write_text("KEY = 'ghp_1234567890abcdef'\n# ```\nprivate_design()\n" + "#" * 9000, encoding="utf-8")
        (self.project / "pcb_spec.json").write_text('{"source": {"file": "/Users/alice/board.kicad_pcb"}}', encoding="utf-8")

    def diagnostics(self, result):
        return json.loads(result["body"].split("```json\n", 1)[1].split("\n```", 1)[0])

    def test_answer_and_file(self):
        result = self.draft(self.project, title="Leak in /Users/alice/x", labels=["bug", "bug,physics"], repro="1. step")
        path = self.project.resolve() / "issue_draft.md"
        self.assertEqual((result["ok"], result["submitted"], result["draftPath"]), (True, False, str(path)))
        self.assertEqual(path.read_text(encoding="utf-8"), result["body"])
        self.assertEqual([p.name for p in self.project.iterdir()], ["issue_draft.md"])
        self.assertEqual((result["title"], result["labels"], result["redactions"]), ("Leak in ~/x", ["bug", "physics"], 1))
        self.assertIn("explicit user approval", result["nextAction"])
        url = urlsplit(result["githubUrl"])
        self.assertEqual((url.netloc, url.path), ("github.com", "/notef-neighbor/t3-build/issues/new"))
        self.assertEqual(parse_qs(url.query), {"title": ["Leak in ~/x"], "body": [result["body"]], "labels": ["bug,physics"]})
        for heading in ("## Environment", "## Summary", "## Reproduction / Steps", "## Diagnostics", "`t3build report`"):
            self.assertIn(heading, result["body"])
        self.assertEqual(self.diagnostics(result)["doctor"], {
            **{k: HEALTH[k] for k in ("ok", "coreReady", "electronicsReady", "missing", "coreMissing", "optionalMissing")}, "t3-pcb": "9.8.7",
        })  # fmt: skip

    def test_diagnostics_without_code(self):
        self.fill()
        result = self.draft(self.project)
        found = self.diagnostics(result)
        self.assertEqual(found["physics"], {
            "mode": "mechanism", "revision": "r1", "stable": False, "warnings": ["Coupling error 0.2"], "scope": {"notEvaluated": ["slip"]},
        })  # fmt: skip
        self.assertEqual(found["lastError"], {
            "command": "step", "error": {"type": "ValueError", "message": "missing <project>/x.step, token=<REDACTED>", "line": 4},
            "laterRunSucceeded": True,
        })  # fmt: skip
        for private in ("private_", "private title", "77777", "88888", "alice", "secret-gadget", *SECRETS):
            self.assertNotIn(private, result["body"])

    def test_attachments_on_request(self):
        self.fill()
        result = self.draft(self.project, include_design=True, include_board=True)
        body = result["body"]
        self.assertIn("private_line()", body)
        self.assertIn("````python\nKEY = '<REDACTED>'\n# ```\nprivate_design()", body)
        self.assertIn("[cut after 8 KB]\n````", body)
        self.assertLess(body.count("#"), 8300)
        self.assertIn('"file": "~/board.kicad_pcb"', body)
        self.assertNotIn("alice", body)
        shown = parse_qs(urlsplit(result["githubUrl"]).query)["body"][0]
        self.assertLessEqual(len(quote(shown, safe="")), report.MAX_URL_BODY)
        self.assertIn("issue_draft.md", shown)

    def test_long_text_in_the_link(self):
        for summary in ("歯車が滑る。" * 900, "```\n" + "line\n" * 3000 + "```"):
            result = self.draft(summary=summary)
            shown = parse_qs(urlsplit(result["githubUrl"]).query)["body"][0]
            self.assertLessEqual(len(quote(shown, safe="")), report.MAX_URL_BODY)
            self.assertGreater(len(quote(shown, safe="")), report.MAX_URL_BODY - 300)
            self.assertEqual(shown.count("```") % 2, 0)
            self.assertIn(summary, result["body"])

    def test_damaged_project_is_reported(self):
        (self.project / "try_physics.json").write_text("{", encoding="utf-8")
        (self.project / ".live").mkdir()
        (self.project / ".live" / "events.jsonl").write_text('[1]\n{"type":"run.end","ok":false,"interrupted":true}\n', encoding="utf-8")
        with mock.patch.object(doctor, "doctor", side_effect=RuntimeError("broken")):
            found = self.diagnostics(self.draft(self.project))
        self.assertIn("broken", found["doctor"]["unreadable"])
        self.assertIn("unreadable", found["lastError"])

    def test_without_engine(self):
        (self.root / "cache").mkdir()
        (self.root / "cache" / "setup.log").write_text("No wheel for /Users/alice/x", encoding="utf-8")
        with mock.patch.object(environment, "ready", return_value=None):
            result = self.draft()
        self.assertEqual(self.diagnostics(result)["setupLog"], "No wheel for ~/x")
        self.assertEqual(result["draftPath"], str((self.root / "cache" / "issue_draft.md").resolve()))

    def test_missing_folder_and_wrong_input(self):
        self.assertIn("No such project folder", self.draft(self.root / "typo")["warning"])
        for wrong in ({"title": " "}, {"title": "x" * 201}, {"summary": ""}, {"kind": "rant"}, {"repo": "x"}, {"repo": "a/b\n"}, {"repo": "a/b?c"}):
            with self.subTest(wrong), self.assertRaises(ValueError):
                self.draft(**wrong)


class OfflineDoctor(unittest.TestCase):
    def test_neither_installs_nor_looks_for_updates(self):
        never = AssertionError("not offline")
        with mock.patch.object(environment, "ready", return_value=None), mock.patch.object(environment, "wait", side_effect=never), \
                mock.patch.object(doctor, "check_update", side_effect=never):  # fmt: skip
            health = doctor.doctor(offline=True)
        self.assertEqual((health["coreReady"], health["update"]), (False, None))


class Submit(Base):
    def submit(self, answers, **more):
        """Answers of gh in order. Returns the result and the commands."""
        answers = [a if isinstance(a, Exception) else subprocess.CompletedProcess([], *a) for a in answers]
        with mock.patch.object(report.shutil, "which", return_value="/bin/gh"), \
                mock.patch.object(report.subprocess, "run", side_effect=answers) as run:  # fmt: skip
            result = self.draft(self.project, submit=True, **more)
        return result, [call.args[0][1:] for call in run.call_args_list]

    def test_creates_the_issue(self):
        url = "https://github.com/a/b/issues/7"
        result, calls = self.submit([(0, "", ""), (0, url + "\n", "")], labels=["bug"], repo="a/b", title="See /Users/alice/x")
        self.assertEqual((result["ok"], result["submitted"], result["issueUrl"]), (True, True, url))
        self.assertEqual(calls[0][:2], ["auth", "status"])
        self.assertEqual(calls[1], ["issue", "create", "--repo", "a/b", "--title", "See ~/x", "--body-file", result["draftPath"], "--label", "bug"])

    def test_unknown_label_is_left_out(self):
        answers = [(0, "", ""), (1, "", "could not add label: 'odd' not found"), (0, "https://github.com/a/b/issues/8", "")]
        result, calls = self.submit(answers, labels=["odd"])
        self.assertEqual((result["submitted"], result["labelsDropped"]), (True, ["odd"]))
        self.assertNotIn("--label", calls[2])

    def test_failures_are_answers(self):
        for answers, reason in (
            ([(1, "", "not logged in")], "gh auth login"),
            ([subprocess.TimeoutExpired("gh", 10)], "auth status"),
            ([(0, "", ""), (1, "", "HTTP 502 /Users/alice/x")], "HTTP 502 ~/x"),
            ([(0, "", ""), subprocess.TimeoutExpired("gh", 60)], "may exist"),
        ):
            with self.subTest(reason):
                result, calls = self.submit(answers, labels=["bug"])
                self.assertEqual((result["ok"], result["submitted"], len(calls)), (True, False, len(answers)))
                self.assertIn(reason, result["reason"])
                self.assertIn("issues/new?", result["githubUrl"])
                self.assertTrue(Path(result["draftPath"]).is_file())

    def test_without_gh(self):
        with mock.patch.object(report.shutil, "which", return_value=None):
            result = self.draft(submit=True)
        self.assertEqual((result["ok"], result["submitted"]), (True, False))
        self.assertIn("not installed", result["reason"])


class CommandLine(Base):
    def call(self, *argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), mock.patch.object(environment, "wait", side_effect=AssertionError("asked for the engine")), \
                mock.patch.object(report, "_submit", side_effect=AssertionError("submitted")):  # fmt: skip
            code = cli.main(["report", *argv])
        return code, json.loads(out.getvalue())

    def test_with_and_without_a_project(self):
        code, result = self.call(str(self.project), "--title", "T", "--summary", "S", "--label", "a", "--label", "b", "--repo", "a/b")
        self.assertEqual((code, result["submitted"], result["labels"], result["repo"]), (0, False, ["a", "b"], "a/b"))
        self.assertTrue((self.project / "issue_draft.md").is_file())
        file = self.root / "mine.md"
        code, result = self.call("--title", "T", "--summary", "S", "--kind", "feature", "-o", str(file))
        self.assertEqual((code, result["kind"], result["draftPath"]), (0, "feature", str(file.resolve())))

    def test_submit_is_passed_on(self):
        with contextlib.redirect_stdout(io.StringIO()), mock.patch.object(report, "draft_report", return_value={}) as made:
            cli.main(["report", "--title", "T", "--summary", "S"])
            cli.main(["report", "--title", "T", "--summary", "S", "--submit"])
        self.assertEqual([call.kwargs["submit"] for call in made.call_args_list], [False, True])


if __name__ == "__main__":
    unittest.main(verbosity=2)
