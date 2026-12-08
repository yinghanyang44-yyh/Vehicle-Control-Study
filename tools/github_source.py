"""Fetch exact GitHub trees and blobs through the authenticated gh client."""

import base64
import binascii
import hashlib
import json
import os
import re
import subprocess
from urllib.parse import quote

from study_policy import MAX_BYTES, ROOT, SHA1, SOURCES, StudyError, require


class GitHub:
    def __init__(self):
        self.trees = {}
        self.commits = {}

    def api(self, source, endpoint):
        repo = SOURCES[source]
        environment = os.environ.copy()
        environment.update(GH_HOST="github.com", GH_PROMPT_DISABLED="1")
        environment.pop("GH_DEBUG", None)
        try:
            result = subprocess.run(
                ["gh", "api", "--hostname", "github.com", "--method", "GET",
                 f"repos/{repo}/{endpoint}"],
                cwd=ROOT, env=environment, capture_output=True, timeout=120, check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            raise StudyError("GitHub read could not start or timed out") from None
        # Avoid echoing GitHub or CLI diagnostics that could contain private data.
        require(result.returncode == 0, f"GitHub read failed for {source} ({result.returncode})")
        try:
            data = json.loads(result.stdout)
        except (ValueError, RecursionError):
            raise StudyError(f"invalid GitHub response for {source}") from None
        require(isinstance(data, dict), f"invalid GitHub response for {source}")
        return data

    def commit_tree(self, source, commit):
        require(isinstance(commit, str) and SHA1.fullmatch(commit), "invalid GitHub commit")
        key = (source, commit)
        if key not in self.commits:
            reply = self.api(source, "git/commits/" + commit)
            tree = reply.get("tree")
            tree_sha = tree.get("sha") if isinstance(tree, dict) else None
            require(reply.get("sha") == commit and isinstance(tree_sha, str)
                    and SHA1.fullmatch(tree_sha), "GitHub commit/tree identity mismatch")
            self.commits[key] = tree_sha
        return self.commits[key]

    def tree(self, source, tree_sha):
        key = (source, tree_sha)
        if key not in self.trees:
            reply = self.api(source, "git/trees/" + tree_sha)
            entries = reply.get("tree")
            require(reply.get("sha") == tree_sha and reply.get("truncated") is False
                    and isinstance(entries, list), "incomplete or incorrect GitHub tree")
            by_name = {}
            for entry in entries:
                require(isinstance(entry, dict) and isinstance(entry.get("path"), str)
                        and entry["path"] not in by_name, "invalid GitHub tree entries")
                by_name[entry["path"]] = entry
            self.trees[key] = by_name
        return self.trees[key]

    def entry(self, source, commit, path):
        tree_sha = self.commit_tree(source, commit)
        parts = path.split("/")
        for index, part in enumerate(parts):
            entry = self.tree(source, tree_sha).get(part)
            if entry is None:
                return None
            tree_sha = entry.get("sha")
            require(isinstance(tree_sha, str) and SHA1.fullmatch(tree_sha),
                    "invalid Git object identity")
            if index < len(parts) - 1:
                require((entry.get("type"), entry.get("mode")) == ("tree", "040000"),
                        "source ancestor is not a regular tree")
        return entry

    def blob(self, source, commit, path, max_size=MAX_BYTES):
        entry = self.entry(source, commit, path)
        require(entry is not None, f"approved source file missing: {source}/{path}")
        self.checked_size(entry, max_size)
        return self.read_entry(source, entry)

    @staticmethod
    def checked_size(entry, max_size):
        require(entry.get("type") == "blob" and entry.get("mode") in {"100644", "100755"},
                "source file must be a regular Git blob")
        size = entry.get("size")
        require(type(size) is int and 0 <= size <= max_size,
                "source blob exceeds the remaining import budget or has invalid size")
        return size

    def read_entry(self, source, entry):
        blob_sha = entry["sha"]
        size = entry["size"]
        reply = self.api(source, "git/blobs/" + blob_sha)
        require(reply.get("sha") == blob_sha and reply.get("size") == size
                and reply.get("encoding") == "base64" and isinstance(reply.get("content"), str),
                "GitHub blob identity, encoding or size mismatch")
        encoded = "".join(reply["content"].splitlines())
        require(len(encoded) == 4 * ((size + 2) // 3), "GitHub base64 blob size mismatch")
        try:
            content = base64.b64decode(encoded, validate=True)
        except (ValueError, binascii.Error):
            raise StudyError("invalid GitHub base64 blob") from None
        git_object = f"blob {len(content)}\0".encode() + content
        require(len(content) == size and hashlib.sha1(git_object, usedforsecurity=False).hexdigest()
                == blob_sha, "GitHub blob content mismatch")
        return content

    def resolve_branch(self, source, branch):
        require(isinstance(branch, str)
                and re.fullmatch(r"refs/heads/[A-Za-z0-9._/-]+", branch)
                and ".." not in branch and all(part and not part.startswith(".")
                    and not part.endswith((".", ".lock")) for part in branch.split("/")),
                "candidate ref must be a full GitHub branch ref")
        reply = self.api(source, "git/ref/" + quote(branch.removeprefix("refs/")))
        obj = reply.get("object")
        require(reply.get("ref") == branch and isinstance(obj, dict)
                and obj.get("type") == "commit" and isinstance(obj.get("sha"), str)
                and SHA1.fullmatch(obj["sha"]), "candidate branch did not resolve to an exact commit")
        return obj["sha"]
