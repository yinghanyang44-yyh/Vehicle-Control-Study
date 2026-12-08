"""Build the deterministic source bundle and its local reading index."""

from urllib.parse import quote

from study_policy import (
    CHAPTERS, GEN, MAX_BYTES, MAX_FILES, SOURCES, STATUSES,
    StudyError, json_bytes, read_text, require, sha256,
)


def markdown_text(value):
    # Keep reviewed claims as plain text even when they contain markup.
    for character in "\\*_" + chr(96) + "[]<>":
        value = value.replace(character, "\\" + character)
    return value


def build_bundle(pins, contents):
    index = ["# 固定来源索引", "", "每条记录对应一份本地文件。业务日期来自批准清单。", ""]
    navigation = ["# 固定文件导航", "", "[阅读出处和证据边界](SOURCE_INDEX.md)", ""]
    bundle = {}
    for pin in pins:
        target = pin["target"]
        data = contents[target]
        body = read_text(data, target)
        require(sha256(data) == pin["sha256"], f"SHA256 mismatch: {target}")
        if "lines" in pin:
            require(pin["lines"][1] <= len(body.splitlines()),
                    f"source line range exceeds file: {target}")
        bundle[f"{GEN}/files/{target}"] = data
        local_link = "files/" + quote(target)
        source_location = "/".join((SOURCES[pin["source"]], "blob", pin["commit"], quote(pin["path"])))
        line_suffix = ""
        if "lines" in pin:
            start, end = pin["lines"]
            line_suffix = f"#L{start}-L{end}" if start != end else f"#L{start}"
        index += [
            f"## {markdown_text(target)}", "",
            f"- [库内完整文件]({local_link})",
            f"- [GitHub 固定出处](https://github.com/{source_location}{line_suffix})",
            f"- 源仓库 {SOURCES[pin['source']]}",
            f"- 提交 {pin['commit']}",
            f"- 源路径 {markdown_text(pin['path'])}",
            f"- SHA256 {pin['sha256']}",
            f"- 业务日期 {pin['business_date']}",
            f"- 证据状态 {STATUSES[pin['status']]}",
            f"- 结论 {markdown_text(pin['claim'])}",
            f"- 适用边界 {markdown_text(pin['scope'])}",
            "- 对应章节 " + "、".join(sorted(pin["chapters"])),
        ]
        if "lines" in pin:
            index.append(f"- 相关源行 {start}–{end}")
        if "pr" in pin:
            index.append(f"- 补充出处 [PR #{pin['pr']}](https://github.com/"
                         f"{SOURCES[pin['source']]}/pull/{pin['pr']})")
        index.append("")
    if pins:
        for chapter in CHAPTERS:
            members = [pin for pin in pins if chapter in pin["chapters"]]
            if members:
                navigation += [f"## [第 {chapter} 章](../../{chapter}/README.md)", ""]
                for pin in members:
                    label = markdown_text(pin["target"])
                    navigation.append(f"- [{label}](files/{quote(pin['target'])})"
                                      f" · {STATUSES[pin['status']]}")
                navigation.append("")
    else:
        empty = ["当前批准清单为空。源审计完成后再登记固定材料。", ""]
        index += empty
        navigation += empty
    bundle[f"{GEN}/README.md"] = "\n".join(navigation).encode()
    bundle[f"{GEN}/SOURCE_INDEX.md"] = "\n".join(index).encode()
    inventory = {path.removeprefix(GEN + "/"): sha256(data) for path, data in bundle.items()}
    bundle[f"{GEN}/inventory.json"] = json_bytes(inventory)
    return bundle


def budget(files):
    size = sum(map(len, files.values()))
    require(len(files) <= MAX_FILES and size <= MAX_BYTES,
            f"import budget exceeded: {len(files)} files, {size} bytes")
    return size


def diff_bundle(actual, expected):
    for path in sorted(actual.keys() | expected.keys()):
        if path not in actual:
            yield "missing", path
        elif path not in expected:
            yield "extra", path
        elif actual[path] != expected[path]:
            yield "changed", path


def verify_previous(actual):
    from study_policy import parse_json

    if not actual:
        return
    marker = f"{GEN}/inventory.json"
    require(marker in actual, "existing generated tree lacks the inventory")
    previous = parse_json(actual[marker], marker)
    require(isinstance(previous, dict), "invalid generated inventory")
    observed = {
        path.removeprefix(GEN + "/"): sha256(data)
        for path, data in actual.items() if path != marker
    }
    require(previous == observed, "existing generated files differ from their inventory")
