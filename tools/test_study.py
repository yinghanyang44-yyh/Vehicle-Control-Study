"""Offline regression tests for the update and import gates."""

import base64
import contextlib
import hashlib
import io
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from github_source import GitHub
from study_bundle import build_bundle, budget, render_excerpt
from study_policy import (
    APPROVALS, CATALOG, CHAPTERS, GEN, MAX_BYTES, MAX_FILES, ROOT, TRANSACTION,
    StudyError, json_bytes, load_pins, parse_json, read_text, scan, sha256,
)
from update_study import describe_candidates, publish, recover, update
from verify_study import check_links, verify_files

PAYLOAD = b"function y = example(x)\ny = x;\nend\n"
PIN = {
    "source": "master", "commit": "1" * 40, "path": "src/example.m",
    "target": "example/example.m", "sha256": sha256(PAYLOAD),
    "chapters": ["01", "11"], "status": "engineering_candidate",
    "business_date": "2026-12-08", "claim": "Fixture for file retrieval.",
    "scope": "Synthetic input.", "lines": [1, 2],
}


def approvals(*pins):
    return json_bytes({"schema": 1, "pins": pins})


class FixtureGitHub(GitHub):
    def __init__(self, mode="100644"):
        super().__init__()
        self.calls = []
        self.git_sha = hashlib.sha1(
            f"blob {len(PAYLOAD)}\0".encode() + PAYLOAD, usedforsecurity=False
        ).hexdigest()
        self.replies = {
            "git/commits/" + PIN["commit"]: {"sha": PIN["commit"], "tree": {"sha": "2" * 40}},
            "git/trees/" + "2" * 40: {
                "sha": "2" * 40, "truncated": False, "tree": [
                    {"mode": "040000", "type": "tree", "sha": "3" * 40, "path": "src"},
                ],
            },
            "git/trees/" + "3" * 40: {
                "sha": "3" * 40, "truncated": False, "tree": [
                    {"mode": mode, "type": "blob", "sha": self.git_sha,
                     "path": "example.m", "size": len(PAYLOAD)},
                ],
            },
            "git/blobs/" + self.git_sha: {
                "sha": self.git_sha, "size": len(PAYLOAD), "encoding": "base64",
                "content": base64.b64encode(PAYLOAD).decode(),
            },
            "git/ref/heads/review/next": {
                "ref": "refs/heads/review/next", "object": {"type": "commit", "sha": "5" * 40},
            },
            "git/commits/" + "5" * 40: {"sha": "5" * 40, "tree": {"sha": "2" * 40}},
        }

    def api(self, source, endpoint):
        self.calls.append((source, endpoint))
        return self.replies[endpoint]


class PolicyTests(unittest.TestCase):
    def test_path_and_pin_boundaries(self):
        for changes in (
            {"path": "../escape.m"},
            {"target": "AUX.m"},
            {"path": ".env"},
            {"path": "vendor/example.m"},
            {"path": "RAW/example.csv", "target": "example.csv"},
            {"commit": "main"},
            {"source": "different"},
            {"status": "accepted"},
            {"lines": [False, 2]},
        ):
            with self.subTest(changes=changes), self.assertRaises(StudyError):
                load_pins(approvals(PIN | changes))
        with self.assertRaisesRegex(StudyError, "duplicate"):
            load_pins(approvals(PIN, PIN | {"target": "other.m", "path": "other.m"}))
        with self.assertRaisesRegex(StudyError, "casing"):
            load_pins(approvals(PIN, PIN | {"target": "Example/other.m",
                                          "path": "other.m", "sha256": "a" * 64}))

    def test_sensitive_file_fingerprints(self):
        samples = (b"ghp_" + b"x" * 36, b"C" + b":\\Users\\alice",
                   b"alice@" + b"163.com", b"bad\x00text")
        for data in samples:
            with self.subTest(size=len(data)), self.assertRaises(StudyError):
                read_text(data, "fixture")

    def test_file_and_size_budget(self):
        self.assertEqual(budget({str(i): b"" for i in range(MAX_FILES)}), 0)
        with self.assertRaises(StudyError):
            budget({str(i): b"" for i in range(MAX_FILES + 1)})

        class LargePayload:
            def __len__(self):
                return MAX_BYTES + 1

        with self.assertRaises(StudyError):
            budget({"fixture": LargePayload()})

    def test_markdown_links(self):
        path = "01/README.md"
        files = {path: "# 轮地 能力\n".encode(), "README.md": (
            '[go](01/README.md#轮地-能力)\n[by ref][target]\n\n'
            '[target]: 01/README.md "title"\n'
            '~~~md\n[ignored](missing.md)\n~~~\n'
        ).encode()}
        check_links(files)
        for bad_link in (
            b"[missing](01/unknown.md)", b"[broken](01/README.md#no-anchor)",
            b"[escape](%2e%2e/README.md)", b"[empty ref][missing]",
        ):
            with self.subTest(link=bad_link), self.assertRaises(StudyError):
                check_links(files | {"README.md": bad_link})

    def test_github_identity_mode_and_size(self):
        client = FixtureGitHub()
        self.assertEqual(client.blob("master", PIN["commit"], PIN["path"]), PAYLOAD)
        self.assertEqual(len(client.calls), 4)
        for mode in ("120000", "160000"):
            with self.assertRaisesRegex(StudyError, "regular"):
                FixtureGitHub(mode).blob("master", PIN["commit"], PIN["path"])
        with self.assertRaisesRegex(StudyError, "budget"):
            client.blob("master", PIN["commit"], PIN["path"], len(PAYLOAD) - 1)
        client.replies["git/blobs/" + client.git_sha]["content"] = base64.b64encode(
            PAYLOAD.replace(b"x", b"z")
        ).decode()
        with self.assertRaisesRegex(StudyError, "content mismatch"):
            client.blob("master", PIN["commit"], PIN["path"])

    def test_symlink_is_rejected(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as directory:
            root = Path(directory)
            blob = root / "real.md"
            blob.write_bytes(b"# real\n")
            try:
                (root / "fake.md").symlink_to(blob)
            except OSError:
                self.skipTest("creating symlinks requires host permission")
            with self.assertRaisesRegex(StudyError, "symlink or reparse"):
                scan(root)


class UpdateTests(unittest.TestCase):
    def setUp(self):
        base = {name: b"# Fixture\n" for name in ("README.md", "SOURCE_INDEX.md", "GEMINI_GUIDE.md")}
        chapters = []
        for chapter in CHAPTERS:
            title = f"Fixture {chapter}"
            chapters.append({"id": chapter, "title": title, "depends_on": [], "state": "pending"})
            base[f"{chapter}/README.md"] = f"# {title}\n\n学习状态 **待源审计**\n".encode()
        base["study.json"] = json_bytes({"schema": 1, "chapters": chapters})
        temporary = tempfile.TemporaryDirectory(dir=ROOT)
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        for name, data in (base | {APPROVALS: approvals()} | build_bundle([], {})).items():
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        self.output = io.StringIO()
        redirect = contextlib.redirect_stdout(self.output)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)

    def pin(self, **changes):
        (self.root / APPROVALS).write_bytes(approvals(PIN | changes))

    def test_empty_fixture_and_import_hold(self):
        client = FixtureGitHub()
        before = scan(self.root)
        update(self.root, client, check=True)
        update(self.root, client, check=False)
        self.assertEqual(client.calls, [])
        self.assertEqual(scan(self.root), before)
        with self.assertRaisesRegex(StudyError, "import HOLD"):
            verify_files(before, import_ready=True)

    def test_fixed_fixture_update_and_read_only_check(self):
        self.pin()
        before = scan(self.root)
        with self.assertRaisesRegex(StudyError, "update required"):
            update(self.root, FixtureGitHub(), check=True)
        self.assertEqual(scan(self.root), before)
        update(self.root, FixtureGitHub(), check=False)
        refreshed = scan(self.root)
        self.assertEqual(refreshed[f"{GEN}/files/{PIN['target']}"], PAYLOAD)
        update(self.root, FixtureGitHub(), check=True)
        update(self.root, FixtureGitHub(), check=False)
        self.assertEqual(scan(self.root), refreshed)
        self.assertEqual(verify_files(refreshed)[2], 1)

    def test_import_ready_fixture(self):
        self.pin()
        update(self.root, FixtureGitHub(), check=False)
        files = scan(self.root)
        catalog = parse_json(files[CATALOG], CATALOG)
        for chapter in catalog["chapters"]:
            chapter["state"] = "ready"
            path = f"{chapter['id']}/README.md"
            files[path] = files[path].decode().replace("待源审计", "已审阅").encode()
        files[CATALOG] = json_bytes(catalog)
        self.assertEqual(verify_files(files, import_ready=True)[2:], (1, []))

    def test_retained_archive_matches_fixed_member(self):
        member = "native/executed_source_snapshot/" + PIN["path"]
        index = "integration/evidence/run/originals/INDEX.json"
        archive = dict(index=index, member=member, vehicle_commit="9" * 40,
                       run_mode="test activation", original_sha256=PIN["sha256"], changes="none")
        self.pin(archive=archive)
        path = self.root / "11/snapshots" / PIN["target"]
        path.parent.mkdir(parents=True)
        path.write_bytes(PAYLOAD)
        remote_index = json_bytes({"members": {member: {"sha256": sha256(PAYLOAD)}}})
        client = FixtureGitHub()
        with patch.object(client, "blob", return_value=remote_index) as fetch:
            update(self.root, client, check=False)
            update(self.root, client, check=True)
        self.assertEqual(fetch.call_count, 2)
        self.assertFalse((self.root / GEN / "files" / PIN["target"]).exists())
        path.write_bytes(b"altered")
        with patch.object(client, "blob", return_value=remote_index), self.assertRaises(StudyError):
            update(self.root, client, check=True)

    def test_redaction_deterministic_and_enforces_original_hash(self):
        excerpt = dict(original_sha256=PIN["sha256"], omit_lines=[2])
        redacted = render_excerpt(PAYLOAD, excerpt)
        self.assertNotIn(b"y = x;", redacted)
        self.pin(excerpt=excerpt, target="example.m.md", sha256=sha256(redacted))
        update(self.root, FixtureGitHub(), check=False)
        update(self.root, FixtureGitHub(), check=True)
        with self.assertRaisesRegex(StudyError, "original SHA256"):
            render_excerpt(b"spoofed", excerpt)

    def test_failed_hash_keeps_old_output(self):
        self.pin(sha256="a" * 64)
        before = scan(self.root)
        with self.assertRaisesRegex(StudyError, "SHA256 mismatch"):
            update(self.root, FixtureGitHub(), check=False)
        self.assertEqual(scan(self.root), before)
        self.assertFalse((self.root / TRANSACTION).exists())

    def test_rename_failure_rolls_back(self):
        before = scan(self.root)
        bundle = build_bundle([PIN], {PIN["target"]: PAYLOAD})
        rename = Path.rename

        def fail_install(path, target):
            if path.name == "next":
                raise PermissionError("injected failure")
            return rename(path, target)

        with patch.object(Path, "rename", fail_install), self.assertRaises(PermissionError):
            publish(self.root, before, bundle)
        self.assertEqual(scan(self.root), before)
        self.assertFalse((self.root / TRANSACTION).exists())

    def test_recover_restores_interrupted_swap(self):
        before = scan(self.root)
        transaction = self.root / TRANSACTION
        transaction.mkdir()
        (self.root / GEN).rename(transaction / "previous")
        with self.assertRaises(StudyError):
            scan(self.root)
        recover(self.root)
        self.assertEqual(scan(self.root), before)

    def test_candidate_reports_without_requesting_blob(self):
        self.pin()
        before = scan(self.root)
        client = FixtureGitHub()
        describe_candidates(before, client, ["master=refs/heads/review/next"])
        self.assertIn("UNCHANGED src/example.m", self.output.getvalue())
        self.assertFalse(any("git/blobs/" in endpoint for _, endpoint in client.calls))
        self.assertEqual(scan(self.root), before)


if __name__ == "__main__":
    unittest.main(verbosity=2)
