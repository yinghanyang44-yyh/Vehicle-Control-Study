"""Refresh approved GitHub files or report explicit upstream candidates."""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
import shutil
import sys

# Both the direct Python entry point and the wrapper must leave --check read-only.
sys.dont_write_bytecode = True

from github_source import GitHub
from study_bundle import build_bundle, diff_bundle, payload_path, render_excerpt, verify_previous
from study_policy import (
    APPROVALS, GEN, MAX_BYTES, ROOT, SOURCES, TRANSACTION, StudyError,
    load_pins, local_kind, require, scan,
)
from verify_study import verify_files


def current_pins(files):
    require(APPROVALS in files, "approved source manifest is missing")
    return load_pins(files[APPROVALS])


def rebuild(pins, client, base):
    remaining = MAX_BYTES - sum(map(len, base.values()))
    contents = {}
    archive_indexes = {}
    direct_pins = []
    for pin in pins:
        if "archive" not in pin:
            direct_pins.append(pin)
            continue
        path = payload_path(pin)
        require(path in base, f"approved retained file is missing: {path}")
        check_archive_member(pin, client, archive_indexes)
        contents[pin["target"]] = base[path]

    def locate(pin):
        entry = client.entry(pin["source"], pin["commit"], pin["path"])
        require(entry is not None, f"approved source file missing: {pin['target']}")
        return entry

    def download(request):
        pin, entry = request
        data = client.read_entry(pin["source"], entry)
        return render_excerpt(data, pin["excerpt"]) if "excerpt" in pin else data

    if direct_pins:
        with ThreadPoolExecutor(max_workers=6) as pool:
            requests = []
            for pin, entry in zip(direct_pins, pool.map(locate, direct_pins)):
                remaining -= client.checked_size(entry, remaining)
                requests.append((pin, entry))
            for (pin, _), data in zip(requests, pool.map(download, requests)):
                contents[pin["target"]] = data
    return build_bundle(pins, contents)


def check_archive_member(pin, client, indexes):
    archive = pin["archive"]
    key = (pin["source"], pin["commit"], archive["index"])
    if key not in indexes:
        data = client.blob(*key, 2_000_000)
        try:
            index = json.loads(data)
        except (ValueError, RecursionError):
            raise StudyError("invalid remote archive index") from None
        members = index.get("members") if isinstance(index, dict) else None
        require(isinstance(members, dict), "remote archive index lacks member map")
        indexes[key] = members
    member = indexes[key].get(archive["member"])
    require(isinstance(member, dict) and member.get("sha256") == archive["original_sha256"],
            f"fixed archive member hash mismatch: {pin['target']}")


def generated(files):
    return {path: data for path, data in files.items() if path.startswith(GEN + "/")}


def publish(root, snapshot, bundle):
    transaction = root / TRANSACTION
    previous = transaction / "previous"
    next_tree = transaction / "next"
    output = root / GEN
    # mkdir is exclusive. A second updater or checker sees the interrupted/in-use transaction.
    transaction.mkdir()
    moved_previous = False
    installed = False
    try:
        require(scan(root, allow_transaction=True) == snapshot, "study tree changed during fetch")
        next_tree.mkdir()
        for path, data in bundle.items():
            local_path = next_tree / path.removeprefix(GEN + "/")
            local_path.parent.mkdir(parents=True, exist_ok=True)
            local_path.write_bytes(data)
        if output.exists():
            output.rename(previous)
            moved_previous = True
        next_tree.rename(output)
        installed = True
    finally:
        if moved_previous and not installed:
            previous.rename(output)
        shutil.rmtree(transaction)


def recover(root):
    transaction = root / TRANSACTION
    output = root / GEN
    require(local_kind(root / "11") == "dir", "unsafe generation parent")
    require(local_kind(transaction) == "dir", "unsafe transaction directory")
    entries = {path.name: path for path in transaction.iterdir()}
    require(entries.keys() <= {"next", "previous"}, "unexpected interrupted transaction contents")
    for path in entries.values():
        require(local_kind(path) == "dir", "unsafe transaction contents")
        scan(path)
    if output.exists() or output.is_symlink():
        require(local_kind(output) == "dir", "unsafe generated directory")
        actual = {f"{GEN}/{path}": data for path, data in scan(output).items()}
        require(actual, "existing generated tree is empty")
        verify_previous(actual)
    elif "previous" in entries:
        previous = entries["previous"]
        actual = {f"{GEN}/{path}": data for path, data in scan(previous).items()}
        if actual:
            verify_previous(actual)
        previous.rename(output)
    shutil.rmtree(transaction)
    print("Recovered interrupted update; run --check to compare with current pins.")


def update(root, client, *, check):
    snapshot = scan(root)
    pins = current_pins(snapshot)
    actual = generated(snapshot)
    base = {path: data for path, data in snapshot.items() if not path.startswith(GEN + "/")}
    bundle = rebuild(pins, client, base)
    count, size, pinned, pending = verify_files(base | bundle)
    differences = list(diff_bundle(actual, bundle))
    if check:
        require(scan(root) == snapshot, "study tree changed during check")
        for kind, path in differences[:30]:
            print(f"{kind}: {path}")
        require(not differences, f"update required: {len(differences)} generated differences")
    elif differences:
        verify_previous(actual)
        publish(root, snapshot, bundle)
    action = "check" if check else "update"
    print(f"PASS {action}: {count} files, {size} bytes, {pinned} approved files")
    if pending or not pinned:
        print(f"Import HOLD: pending chapters {','.join(pending) or 'none'}; approved files {pinned}")


def describe_candidates(files, client, specs):
    pins = current_pins(files)
    seen = set()
    requests = []
    for spec in specs:
        source, separator, ref = spec.partition("=")
        require(separator and source in SOURCES and ref and (source, ref) not in seen,
                "expected a unique allowed source=refs/heads/branch candidate")
        seen.add((source, ref))
        requests.append((source, ref))
    for source, ref in requests:
        candidate = client.resolve_branch(source, ref)
        print(f"CANDIDATE {source} {ref} {candidate}")
        matches = [pin for pin in pins if pin["source"] == source and "archive" not in pin]
        if not matches:
            print("  No approved paths for comparison.")
        for pin in matches:
            baseline = client.entry(source, pin["commit"], pin["path"])
            require(baseline is not None and baseline.get("type") == "blob"
                    and baseline.get("mode") in {"100644", "100755"},
                    "approved baseline is missing or is not a regular file")
            entry = client.entry(source, candidate, pin["path"])
            if entry is None:
                status = "MISSING"
            elif entry.get("type") != "blob" or entry.get("mode") not in {"100644", "100755"}:
                status = "NON_REGULAR"
            elif (entry["sha"], entry["mode"]) == (baseline["sha"], baseline["mode"]):
                status = "UNCHANGED"
            else:
                status = "CHANGED"
            print(f"  {status} {pin['path']} (approved {pin['commit']})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="read sources and report output drift")
    mode.add_argument("--candidate", action="append", metavar="SOURCE=refs/heads/BRANCH",
                      help="report candidate commit and approved-path changes without writing")
    mode.add_argument("--recover", action="store_true",
                      help="clean up an interrupted swap after confirming the updater has stopped")
    args = parser.parse_args()
    try:
        if args.recover:
            recover(ROOT)
        elif args.candidate:
            describe_candidates(scan(ROOT), GitHub(), args.candidate)
        else:
            update(ROOT, GitHub(), check=args.check)
    except StudyError as error:
        parser.exit(1, f"FAIL {error}\n")
    except (OSError, UnicodeError, RecursionError) as error:
        parser.exit(1, f"FAIL local update error ({type(error).__name__})\n")


if __name__ == "__main__":
    main()
