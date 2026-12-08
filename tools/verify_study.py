"""Verify the local study tree before review or import."""

import argparse
import posixpath
import re
import sys
import unicodedata
from urllib.parse import unquote, urlsplit

sys.dont_write_bytecode = True

from study_bundle import budget, build_bundle, diff_bundle, payload_path
from study_policy import (
    APPROVALS, CATALOG, CHAPTERS, GEN, RETAINED, ROOT, StudyError,
    load_pins, parse_json, require, scan, sha256, single_line,
)

DOCS = ("README.md", "GEMINI_GUIDE.md", "SOURCE_INDEX.md")
CODE = re.compile(r"\.(?:m|py|c|cc|cpp|h|hpp|f|f90|js|ts|jl|rs|ps1|sh|cmd|bat|tex)$", re.I)
HEADING = re.compile(r"^ {0,3}#{1,6} +(.+?)\s*#*\s*$", re.M)
FENCE = re.compile(r"^ {0,3}(" + chr(96) + r"{3,}|~{3,})(.*)$")
INLINE_CODE = re.compile(r"(" + chr(96) + r"+).*?\1")
MATH = re.compile(r"(?<!\\)\$\$.*?(?<!\\)\$\$|(?<!\\)\$(?!\$)[^$\n]*?(?<!\\)\$", re.S)
DESTINATION = r"""(?:<[^<>\n]*>|(?:\\[()]|\([^()\n]*\)|[^\s()])*?)"""
TITLE = r"""(?:\s+(?:"[^"\n]*"|'[^'\n]*'|\([^()\n]*\)))?"""
INLINE = re.compile(r"(?<!\\)\]\(\s*(" + DESTINATION + r")" + TITLE + r"\s*\)")
REFERENCE = re.compile(r"^ {0,3}\[([^\]\n]+)\]:[ \t]*(" + DESTINATION + TITLE + r")\s*$", re.M)
REFERENCE_USE = re.compile(r"(?<!\\)!?\[([^\]\n]+)\][ \t]*\[([^\]\n]*)\]")
HTML_LINK = re.compile(r"""<[^>\n]+\b(?:href|src)\s*=\s*(?:"([^"]*)"|'([^']*)'|([^'"\s>]+))""", re.I)
HTML_ANCHOR = re.compile(r"""<(?:a|[a-z][\w-]*)\b[^>\n]+\b(?:id|name)\s*=\s*['"]([^'"]+)['"]""", re.I)


def markdown_body(text):
    visible = []
    fence = ""
    for line in text.splitlines():
        match = FENCE.match(line)
        if fence:
            if match and match[1].startswith(fence) and not match[2].strip():
                fence = ""
            continue
        if match:
            fence = match[1]
            continue
        if not line.startswith(("    ", "\t")):
            visible.append(line)
    return "\n".join(visible)


def anchor_slug(heading):
    heading = re.sub(r"\[([^\]]+)\]\([^\n]*?\)", r"\1", heading)
    heading = re.sub(r"<[^>]*>", "", heading).lower()
    return "".join(
        "-" if c == " " else c for c in heading.strip()
        if c in " _-" or unicodedata.category(c)[0] in "LMN"
    )


def anchors(markdown):
    known = set(HTML_ANCHOR.findall(markdown))
    headings = [(match.start(), match[1]) for match in HEADING.finditer(markdown)]
    headings.extend((match.start(), match[1]) for match in
                    re.finditer(r"^(?!\s|#)([^\n]+)\n {0,3}(?:=+|-+)\s*$", markdown, re.M))
    used = set()
    for _, heading in sorted(headings):
        base = anchor_slug(heading)
        slug = base
        suffix = 1
        while slug in used:
            slug = f"{base}-{suffix}"
            suffix += 1
        used.add(slug)
    return known | used


def link_targets(markdown):
    # Hide backtick spans in prose, but preserve an inline-code link label.
    prose = MATH.sub("math", INLINE_CODE.sub("code", markdown))
    references = set()
    for match in REFERENCE.finditer(prose):
        title = " ".join(match[1].casefold().split())
        require(title not in references, "duplicate Markdown reference label")
        references.add(title)
        destination = re.fullmatch("(" + DESTINATION + ")" + TITLE, match[2])
        require(destination is not None, "invalid Markdown reference destination")
        yield destination[1]
    for match in REFERENCE_USE.finditer(prose):
        require(" ".join((match[2] or match[1]).casefold().split()) in references,
                "unresolved Markdown reference label")
    yield from (match[1] for match in INLINE.finditer(prose))
    yield from (next(value for value in match.groups() if value is not None)
                for match in HTML_LINK.finditer(prose))


def check_links(files):
    docs = {path: markdown_body(data.decode("utf-8-sig")) for path, data in files.items()
            if path.lower().endswith(".md")}
    headings = {path: anchors(content) for path, content in docs.items()}
    for page, markdown in docs.items():
        try:
            for raw in link_targets(markdown):
                href = raw.removeprefix("<").removesuffix(">").replace(r"\(", "(").replace(r"\)", ")")
                url = urlsplit(href)
                if url.scheme in {"http", "https", "mailto"}:
                    continue
                require(not url.scheme and not url.netloc, "unsupported link scheme or host")
                path = unquote(url.path, errors="strict")
                require(not path.startswith("/") and "\\" not in path,
                        "local links must be repository-relative")
                target = posixpath.normpath(posixpath.join(posixpath.dirname(page), path)) if path else page
                if target not in files:
                    target = posixpath.join(target, "README.md")
                require(target in files, "local link target missing")
                if url.fragment and target in headings:
                    fragment = unquote(url.fragment, errors="strict")
                    require(fragment in headings[target], f"local anchor missing in {target}")
        except (ValueError, UnicodeError) as error:
            # urlsplit errors may embed an untrusted destination; only relay checked diagnostics.
            detail = str(error) if isinstance(error, StudyError) else "malformed Markdown link"
            raise StudyError(f"{page}: {detail}") from None


def verify_files(files, *, import_ready=False):
    total = budget(files)
    required = set(DOCS) | {CATALOG, APPROVALS} | {f"{c}/README.md" for c in CHAPTERS}
    require(required <= files.keys(), "required learning files missing: "
            + ", ".join(sorted(required - files.keys())))
    catalog = parse_json(files[CATALOG], CATALOG)
    require(isinstance(catalog, dict) and set(catalog) == {"schema", "chapters"}
            and type(catalog["schema"]) is int and catalog["schema"] == 1
            and isinstance(catalog["chapters"], list)
            and len(catalog["chapters"]) == len(CHAPTERS), "invalid chapter catalog")
    pending = []
    for chapter, spec in zip(CHAPTERS, catalog["chapters"]):
        require(isinstance(spec, dict) and set(spec) == {"id", "title", "depends_on", "state"}
                and spec["id"] == chapter, f"invalid catalog entry for {chapter}")
        single_line(spec["title"], f"chapter {chapter} title")
        dependencies = spec["depends_on"]
        require(isinstance(dependencies, list) and all(isinstance(d, str) and d in CHAPTERS[:int(chapter)]
                for d in dependencies) and len(set(dependencies)) == len(dependencies),
                f"chapter {chapter}: invalid prerequisites")
        state = spec["state"]
        require(state in ("pending", "ready"), f"chapter {chapter}: invalid readiness")
        if state == "pending":
            pending.append(chapter)
        lines = files[f"{chapter}/README.md"].decode().splitlines()
        require(bool(lines) and lines[0] == f"# {spec['title']}",
                f"chapter {chapter}: heading disagrees with catalog")
        tag = "待源审计" if state == "pending" else "已审阅"
        require(f"学习状态 **{tag}**" in lines, f"chapter {chapter}: readiness disagrees with catalog")

    pins = load_pins(files[APPROVALS])
    contents = {}
    retained = {path for path in files if path.startswith(RETAINED + "/")}
    approved_retained = {payload_path(pin) for pin in pins if "archive" in pin}
    require(retained == approved_retained, "retained snapshots differ from approved paths")
    for pin in pins:
        path = payload_path(pin)
        require(path in files, f"approved file is missing: {path}")
        contents[pin["target"]] = files[path]
    expected = build_bundle(pins, contents)
    actual = {path: data for path, data in files.items() if path.startswith(GEN + "/")}
    differences = list(diff_bundle(actual, expected))
    require(not differences, "generated bundle differs: " +
            ", ".join(f"{kind} {path}" for kind, path in differences[:8]))
    seen = {}
    for path, data in files.items():
        if CODE.search(path):
            digest = sha256(data)
            require(digest not in seen, f"duplicate source file: {path} and {seen.get(digest)}")
            seen[digest] = path
    check_links(files)
    if import_ready:
        require(not pending and pins, "import HOLD: pending chapters "
                + (", ".join(pending) or "none") + f"; approved files {len(pins)}")
    return len(files), total, len(pins), pending


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("scaffold", "import"), default="scaffold")
    args = parser.parse_args()
    try:
        count, size, approved, pending = verify_files(scan(ROOT), import_ready=args.profile == "import")
    except StudyError as error:
        parser.exit(1, f"FAIL {error}\n")
    except (OSError, UnicodeError, RecursionError) as error:
        parser.exit(1, f"FAIL local verification error ({type(error).__name__})\n")
    print(f"PASS {args.profile}: {count} files, {size} bytes, {approved} approved files")
    if pending or not approved:
        print(f"Import HOLD: pending chapters {','.join(pending) or 'none'}; approved files {approved}")


if __name__ == "__main__":
    main()
