"""Standalone tests; use local report fixtures and never connect to a robot."""

import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[2] / "scripts/fetch_inspection_reports.py"
spec = importlib.util.spec_from_file_location("fetch_inspection_reports", SCRIPT)
fetch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fetch)


class FetchInspectionReportsTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="report fetch '")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name) / "remote reports"
        self.root.mkdir()
        self.output = Path(self.temporary.name) / "local reports"

    def report(self, stamp, state="COMPLETED", complete=True):
        directory = self.root / f"inspection_{stamp}-123"
        directory.mkdir()
        (directory / "events.jsonl").write_text('{"event":"巡检"}\n', encoding="utf-8")
        (directory / "event_0001.jpg").write_bytes(b"fixture-image\x00\xff")
        if complete:
            (directory / "summary.json").write_text(json.dumps({"state": state}))
            (directory / (directory.name + ".md")).write_text(
                '# 巡检\n<img src="event_0001.jpg" />\n', encoding="utf-8")
        return directory

    def scan(self):
        result = subprocess.run([sys.executable, "-c", fetch.REMOTE_SCAN, str(self.root)],
                                capture_output=True, text=True, check=True)
        return json.loads(result.stdout)

    def copy(self, remote_path, output):
        source = Path(remote_path)
        shutil.copytree(source, output / source.name)

    def download(self, report, copy=None):
        class LocalRemote:
            pass
        remote = LocalRemote()
        remote.copy = copy or self.copy
        with contextlib.redirect_stdout(io.StringIO()):
            return fetch.download_report(remote, str(self.root), report, self.output)

    def test_sort_by_start_time_skip_incomplete_keep_failed_and_cancelled(self):
        old = self.report("20261019_090000")
        cancelled = self.report("20261020_090000", "CANCELLED")
        failed = self.report("20261021_090000", "FAILED")
        self.report("20261022_090000", complete=False)
        self.report("20261023_090000", "RUNNING")
        os.utime(old, (2000000000, 2000000000))  # mtime must not change ordering.
        data = self.scan()
        self.assertEqual([r["name"] for r in data["reports"]], [failed.name, cancelled.name, old.name])
        self.assertEqual(data["skipped"], 2)
        self.assertEqual(data["root"], str(self.root))
        selected = fetch.select_reports(data["reports"], 1, 2)
        self.assertEqual([r["name"] for r in selected], [cancelled.name, old.name])

    def test_invalid_summary_empty_markdown_and_symlink_are_not_candidates(self):
        bad = self.report("20261021_090000")
        (bad / "summary.json").write_text("broken json")
        empty = self.report("20261021_100000")
        (empty / (empty.name + ".md")).write_text("")
        good = self.report("20261020_090000")
        (self.root / "inspection_20261022_090000-link").symlink_to(good, target_is_directory=True)
        data = self.scan()
        self.assertEqual([r["name"] for r in data["reports"]], [good.name])
        self.assertEqual(data["skipped"], 2)

    def test_offset_outside_available_reports_is_an_error(self):
        with self.assertRaisesRegex(RuntimeError, "offset=1"):
            fetch.select_reports([{"name": "one"}], 1, 1)
        with self.assertRaises(RuntimeError):
            fetch.select_reports([], 0, 1)

    def test_copy_preserves_all_files_and_relative_image_reference(self):
        source = self.report("20261021_090000")
        markdown = self.download(self.scan()["reports"][0])
        self.assertTrue(markdown.is_file())
        self.assertIn('src="event_0001.jpg"', markdown.read_text(encoding="utf-8"))
        for file in source.iterdir():
            self.assertEqual((markdown.parent / file.name).read_bytes(), file.read_bytes())
        self.assertFalse(list(self.output.glob(".fetch-*")))

    def test_existing_report_is_skipped_without_copying(self):
        self.report("20261021_090000")
        report = self.scan()["reports"][0]
        markdown = self.download(report)
        def unexpected_copy(*args):
            self.fail("Existing report must not be downloaded again")
        self.assertEqual(self.download(report, unexpected_copy), markdown)

    def test_failed_or_interrupted_copy_cleans_staging_without_publishing_report(self):
        self.report("20261021_090000")
        report = self.scan()["reports"][0]
        for failure in (RuntimeError, KeyboardInterrupt):
            with self.subTest(failure=failure):
                def interrupted_copy(remote_path, output):
                    self.copy(remote_path, output)
                    raise failure()
                with self.assertRaises(failure):
                    self.download(report, interrupted_copy)
                self.assertEqual(list(self.output.iterdir()), [])

    def test_incomplete_copy_is_never_published(self):
        self.report("20261021_090000")
        report = self.scan()["reports"][0]
        def missing_markdown(remote_path, output):
            self.copy(remote_path, output)
            copied = output / report["name"]
            (copied / (copied.name + ".md")).unlink()
        with self.assertRaisesRegex(RuntimeError, "报告不完整"):
            self.download(report, missing_markdown)
        self.assertEqual(list(self.output.iterdir()), [])

    def test_cli_list_does_not_download_or_create_output(self):
        self.report("20261021_090000")
        data = self.scan()
        with patch.object(fetch.Remote, "scan", return_value=data), \
                patch.object(fetch.Remote, "copy") as copy, \
                contextlib.redirect_stdout(io.StringIO()) as output:
            result = fetch.main(["--list", "--offset", "100", "--output", str(self.output)])
        self.assertEqual(result, 0)
        self.assertIn("20261021_090000", output.getvalue())
        copy.assert_not_called()
        self.assertFalse(self.output.exists())

    def test_cli_downloads_requested_range_under_host_port(self):
        for day in (19, 20, 21):
            self.report(f"202610{day}_090000")
        with patch.object(fetch.Remote, "scan", return_value=self.scan()), \
                patch.object(fetch.Remote, "copy", side_effect=self.copy), \
                contextlib.redirect_stdout(io.StringIO()):
            result = fetch.main(["--host", "robot.example", "--port", "22", "--offset", "1",
                                 "--count", "2", "--output", str(self.output)])
        self.assertEqual(result, 0)
        self.assertEqual(sorted(p.name for p in (self.output / "robot.example_22").iterdir()),
                         ["inspection_20261019_090000-123", "inspection_20261020_090000-123"])

    def test_authentication_uses_environment_not_password_command_argument(self):
        password = "fixture-password"
        with patch.dict(os.environ, {"SSH_PASSWORD": password}), \
                patch.object(fetch.shutil, "which", return_value="/usr/bin/sshpass"), \
                patch.object(fetch.subprocess, "run") as run:
            remote = fetch.Remote("robot.example", "cat", 22)
            remote.run("ssh", [remote.target, "true"], capture=True)
        arguments, options = run.call_args
        self.assertEqual(arguments[0][:2], ["sshpass", "-e"])
        self.assertNotIn(password, arguments[0])
        self.assertEqual(options["env"]["SSHPASS"], password)
        self.assertNotIn("SSH_PASSWORD", options["env"])

    def test_pdf_only_does_not_construct_remote(self):
        with patch.object(fetch, "Remote") as remote, \
                patch.object(fetch, "convert_pdf") as convert:
            self.assertEqual(fetch.main(["--pdf-only", "local report.md"]), 0)
        remote.assert_not_called()
        convert.assert_called_once_with(Path("local report.md"))

    def test_pdf_is_generated_for_each_selected_report_even_when_already_downloaded(self):
        self.report("20261021_090000")
        self.report("20261020_090000")
        arguments = ["--count", "2", "--output", str(self.output), "--pdf"]
        with patch.object(fetch.Remote, "scan", return_value=self.scan()), \
                patch.object(fetch.Remote, "copy", side_effect=self.copy) as copy, \
                patch.object(fetch, "convert_pdf") as convert, \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(fetch.main(arguments), 0)
            self.assertEqual(fetch.main(arguments), 0)
        self.assertEqual(copy.call_count, 2)
        self.assertEqual(convert.call_count, 4)
        self.assertEqual(convert.call_args_list[:2], convert.call_args_list[2:])

    def test_pdf_failure_returns_error_without_removing_download(self):
        self.report("20261021_090000")
        with patch.object(fetch.Remote, "scan", return_value=self.scan()), \
                patch.object(fetch.Remote, "copy", side_effect=self.copy), \
                patch.object(fetch, "convert_pdf", side_effect=RuntimeError("conversion failed")), \
                contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()) as error:
            self.assertEqual(fetch.main(["--pdf", "--output", str(self.output)]), 1)
        self.assertIn("conversion failed", error.getvalue())
        self.assertEqual(len(list(self.output.rglob("*.md"))), 1)

    def test_remote_path_is_shell_quoted(self):
        self.report("20261021_090000")
        def run_local(program, arguments, capture=False):
            self.assertEqual(program, "ssh")
            return subprocess.run(arguments[-1], shell=True, executable="/bin/sh",
                                  capture_output=True, text=True, check=False)
        with patch.object(fetch.Remote, "run", side_effect=run_local):
            data = fetch.Remote("robot.example", "cat", 22).scan(str(self.root))
        self.assertEqual(len(data["reports"]), 1)


if __name__ == "__main__":
    unittest.main()
