"""Shared admission rules for the study bundle."""

import hashlib
import json
import os
import re
import stat
import unicodedata
from datetime import date
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parent.parent
SOURCES = {
    "master": "yinghanyang44-yyh/master-thesis-dctvds",
    "recovery": "yinghanyang44-yyh/offroad-self-recovery-lab",
    "terrain": "yinghanyang44-yyh/offroad-2d-capability-lab",
}
GEN = "11/generated"
RETAINED = "11/snapshots"
TRANSACTION = "11/.study-update"
APPROVALS = "approved_sources.json"
CATALOG = "study.json"
CHAPTERS = tuple(f"{n:02d}" for n in range(12))
MAX_BYTES = 80_000_000
MAX_FILES = 4000
SHA1 = re.compile(r"[0-9a-f]{40}\Z")
SHA256 = re.compile(r"[0-9a-f]{64}\Z")
STATUSES = {
    "validated": "已验证（以引用中的适用边界为准）",
    "engineering_candidate": "工程候选",
    "frozen": "冻结",
    "historical_stopped": "历史停止",
    "historical_failed": "历史失败",
}
TEXT_EXTENSIONS = {
    ".md", ".txt", ".json", ".csv", ".svg", ".tex", ".bib",
    ".m", ".py", ".c", ".cc", ".cpp", ".h", ".hpp", ".f", ".f90",
    ".js", ".ts", ".jl", ".rs", ".ps1", ".sh", ".cmd", ".bat",
}
BLOCKED_NAME = re.compile(
    r"(?i)^(?:env|config|credentials?|secrets?|licen[cs]es?|private[-_]keys?|"
    r"id_(?:rsa|ed25519)|external[-_]assets|vendor|third[-_]party|"
    r"node_modules|__pycache__|raw(?:[-_](?:data|logs?))?|logs?|"
    r"matlab\.lic|slprj|history)(?:[._-]|$)"
)
FINGERPRINTS = {
    "credential": re.compile(
        r"-----BEGIN (?:[A-Z0-9]+ )*PRIVATE KEY-----"
        r"|\b(?:gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{40,}"
        r"|(?:AKIA|ASIA)[A-Z0-9]{16}|AIza[A-Za-z0-9_-]{35}"
        r"|xox[baprs]-[A-Za-z0-9-]{16,}|sk-(?:proj-)?[A-Za-z0-9_-]{24,})\b"
        r"|https?://[^/\s:@]+:[^/\s@]+@",
        re.I,
    ),
    "local absolute path": re.compile(
        r"(?i)(?<![\w/])[a-z]:[\\/](?![\\/])|\\\\[a-z0-9_.-]+\\[a-z0-9_$.-]+"
        r"|(?<![\w/])/(?:Users|home|mnt/[a-z])/[^\s/'\"<>]+"
    ),
    "personal email": re.compile(
        r"(?i)\b[A-Z0-9._%+-]+@(?:gmail\.com|outlook\.com|hotmail\.com|"
        r"qq\.com|163\.com|icloud\.com|yahoo\.com)\b"
    ),
}
UNSAFE_TEXT = re.compile(r"[\x00-\x08\x0b\x0c\x0e-\x1f\x7f]")
RESERVED = re.compile(r"(?i)^(?:con|prn|aux|nul|com[1-9¹²³]|lpt[1-9¹²³])(?:\.|$)")


class StudyError(ValueError):
    """A checked failure whose message can be reported without source bytes."""


def require(condition, message):
    if not condition:
        raise StudyError(message)


def relative_path(value):
    require(isinstance(value, str) and value and len(value) <= 340,
            "expected a bounded repository-relative path")
    require(unicodedata.normalize("NFC", value) == value, "path must use NFC Unicode")
    for part in value.split("/"):
        require(part and part not in {".", ".."} and not part.endswith((".", " "))
                and not part.startswith(" ") and not RESERVED.match(part)
                and not re.search(r'[<>:"\\|?*#%\x00-\x1f\x7f]', part),
                "unsafe repository-relative path")
    return value


def admitted_path(value, *, source=False):
    relative_path(value)
    parts = value.split("/")
    if not source and value in {".gitignore", ".gitattributes"}:
        return
    require(all(not part.startswith(".") and not BLOCKED_NAME.match(part)
                for part in parts), "denied file or directory name")
    require(PurePosixPath(value).suffix.lower() in TEXT_EXTENSIONS,
            "file format outside the study text allowlist")


def read_text(data, label):
    try:
        content = data.decode("utf-8")
    except UnicodeDecodeError:
        raise StudyError(f"{label}: UTF-8 text required") from None
    require(not UNSAFE_TEXT.search(content), f"{label}: binary or control characters")
    for name, pattern in FINGERPRINTS.items():
        require(not pattern.search(content), f"{label}: {name} fingerprint")
    return content


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def json_bytes(value):
    return (json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2) + "\n").encode()


def parse_json(data, label):
    def unique_keys(pairs):
        result = dict(pairs)
        require(len(result) == len(pairs), f"{label}: duplicate JSON key")
        return result

    try:
        return json.loads(read_text(data, label), object_pairs_hook=unique_keys)
    except (json.JSONDecodeError, RecursionError):
        raise StudyError(f"{label}: invalid JSON") from None


def local_kind(path):
    info = path.lstat()
    require(not (getattr(info, "st_file_attributes", 0) & 0x400)
            and not stat.S_ISLNK(info.st_mode), "symlink or reparse point in study tree")
    require(stat.S_ISREG(info.st_mode) or stat.S_ISDIR(info.st_mode),
            "unsupported local file type")
    return "dir" if stat.S_ISDIR(info.st_mode) else "file"


def scan(root=ROOT, *, allow_transaction=False):
    """Read the import tree without following links or loading oversized inputs."""
    files = {}
    seen = set()
    byte_count = 0

    def walk(directory):
        nonlocal byte_count
        for path in sorted(directory.iterdir()):
            rel = path.relative_to(root).as_posix()
            if rel == ".git":
                continue
            kind = local_kind(path)
            if rel == TRANSACTION:
                require(kind == "dir", "unsafe transaction path")
                require(allow_transaction, "update in progress or interrupted; see --recover")
                continue
            relative_path(rel)
            read_text(rel.encode(), "local path")
            folded = rel.casefold()
            require(folded not in seen, "case-insensitive path collision")
            seen.add(folded)
            if kind == "dir":
                require(not path.name.startswith(".") and not BLOCKED_NAME.match(path.name),
                        "denied local directory name")
                walk(path)
                continue
            admitted_path(rel)
            require(len(files) < MAX_FILES, f"import exceeds {MAX_FILES} files")
            with path.open("rb") as stream:
                size = os.fstat(stream.fileno()).st_size
                require(size <= MAX_BYTES - byte_count, f"import exceeds {MAX_BYTES} bytes")
                data = stream.read(size + 1)
                require(len(data) == size, "local file changed during scan")
            byte_count += len(data)
            require(byte_count <= MAX_BYTES, f"import exceeds {MAX_BYTES} bytes")
            read_text(data, rel)
            files[rel] = data

    walk(root)
    return files


def single_line(value, label):
    require(isinstance(value, str) and 0 < len(value) <= 750
            and value.strip() == value and len(value.splitlines()) == 1,
            f"{label}: expected a short single line")
    read_text(value.encode(), label)


def load_pins(data):
    document = parse_json(data, APPROVALS)
    require(isinstance(document, dict) and set(document) == {"schema", "pins"}
            and type(document["schema"]) is int and document["schema"] == 1
            and isinstance(document["pins"], list), "invalid approval manifest")
    pins = document["pins"]
    require(len(pins) <= MAX_FILES, "approval manifest exceeds file limit")
    source_locations = set()
    targets = set()
    directories = {}
    hashes = set()
    required = {"source", "commit", "path", "target", "sha256", "chapters",
                "status", "business_date", "claim", "scope"}
    for index, pin in enumerate(pins, 1):
        label = f"pin {index}"
        require(isinstance(pin, dict) and required <= pin.keys() <= required | {"lines", "pr", "archive", "excerpt"},
                f"{label}: invalid fields")
        for key in ("source", "commit", "path", "target", "sha256",
                    "status", "business_date", "claim", "scope"):
            single_line(pin[key], f"{label} {key}")
        require(pin["source"] in SOURCES and SHA1.fullmatch(pin["commit"])
                and SHA256.fullmatch(pin["sha256"]), f"{label}: invalid source, commit or SHA256")
        require(pin["status"] in STATUSES, f"{label}: invalid evidence status")
        try:
            require(date.fromisoformat(pin["business_date"]).isoformat() == pin["business_date"],
                    f"{label}: expected YYYY-MM-DD")
        except ValueError:
            raise StudyError(f"{label}: invalid business date") from None
        chapters = pin["chapters"]
        require(isinstance(chapters, list) and chapters and
                all(isinstance(chapter, str) and chapter in CHAPTERS for chapter in chapters)
                and len(set(chapters)) == len(chapters), f"{label}: invalid chapters")
        if "lines" in pin:
            lines = pin["lines"]
            require(isinstance(lines, list) and len(lines) == 2
                    and all(type(line) is int for line in lines)
                    and 1 <= lines[0] <= lines[1], f"{label}: invalid source line range")
        if "pr" in pin:
            require(type(pin["pr"]) is int and pin["pr"] > 0, f"{label}: invalid PR number")
        admitted_path(pin["path"], source=True)
        admitted_path(pin["target"], source=True)
        source_suffix = PurePosixPath(pin["path"]).suffix.lower()
        target_suffix = PurePosixPath(pin["target"]).suffix.lower()
        if "archive" in pin:
            validate_archive(pin, label, source_suffix, target_suffix)
            require("excerpt" not in pin, f"{label}: use archive changes for retained excerpts")
        elif "excerpt" in pin:
            excerpt = pin["excerpt"]
            require(isinstance(excerpt, dict) and set(excerpt) == {"original_sha256", "omit_lines"}
                    and target_suffix == ".md", f"{label}: invalid remote excerpt")
            single_line(excerpt["original_sha256"], f"{label} original SHA256")
            omitted = excerpt["omit_lines"]
            require(SHA256.fullmatch(excerpt["original_sha256"]) and isinstance(omitted, list)
                    and omitted and all(type(line) is int and line > 0 for line in omitted)
                    and sorted(set(omitted)) == omitted, f"{label}: invalid excerpt lock")
        else:
            require(source_suffix == target_suffix, f"{label}: target must preserve the source format")
        for parent in PurePosixPath(pin["target"]).parents:
            path = parent.as_posix()
            require(directories.setdefault(path.casefold(), path) == path,
                    f"{label}: inconsistent target directory casing")
        folded = pin["target"].casefold()
        location = (pin["source"], pin["commit"], pin["path"])
        require(folded not in targets and location not in source_locations
                and pin["sha256"] not in hashes, f"{label}: duplicate target, source path or content")
        targets.add(folded)
        source_locations.add(location)
        hashes.add(pin["sha256"])

    for target in targets:
        require(not any(parent.as_posix() in targets for parent in PurePosixPath(target).parents),
                "target file and directory collide")
    return sorted(pins, key=lambda pin: pin["target"].casefold())


def validate_archive(pin, label, source_suffix, target_suffix):
    archive = pin["archive"]
    fields = {"index", "member", "vehicle_commit", "run_mode", "original_sha256", "changes"}
    require(isinstance(archive, dict) and set(archive) == fields, f"{label}: invalid archive fields")
    for field, value in archive.items():
        single_line(value, f"{label} archive {field}")
    admitted_path(archive["index"], source=True)
    require(archive["index"].endswith("/originals/INDEX.json"),
            f"{label}: expected a fixed source archive index")
    relative_path(archive["member"])
    require(archive["member"].endswith("/" + pin["path"])
            and SHA1.fullmatch(archive["vehicle_commit"])
            and SHA256.fullmatch(archive["original_sha256"]), f"{label}: invalid archive provenance")
    exact = pin["sha256"] == archive["original_sha256"]
    require((exact and archive["changes"] == "none" and source_suffix == target_suffix)
            or (not exact and archive["changes"] != "none" and target_suffix == ".md"),
            f"{label}: archive excerpt must describe its changes and use Markdown")
