#!/usr/bin/env python3
"""Convert Classic Unity console output log into standard JUnit XML."""

import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

UNITY_LINE_RE = re.compile(
    r"^(.*?):(\d+):(\w+):(PASS|FAIL|IGNORE)(?::\s*(.*))?$"
)


def normalize_path(raw: str, repo_root: Path) -> str:
    text = raw.replace("\\", "/")
    root = str(repo_root.resolve()).replace("\\", "/").rstrip("/") + "/"
    if text.startswith(root):
        return text[len(root):]
    return text


def parse_unity_log(log_path: Path, repo_root: Path) -> list[dict]:
    results = []
    with log_path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.rstrip("\r\n")
            m = UNITY_LINE_RE.match(line)
            if not m:
                continue
            file_rel = normalize_path(m.group(1), repo_root)
            results.append(
                {
                    "file": file_rel,
                    "line": m.group(2),
                    "name": m.group(3),
                    "status": m.group(4),
                    "message": (m.group(5) or "").strip(),
                }
            )
    return results


def build_junit_xml(results: list[dict], out_path: Path) -> None:
    passed = sum(1 for r in results if r["status"] == "PASS")
    failed = sum(1 for r in results if r["status"] == "FAIL")
    skipped = sum(1 for r in results if r["status"] == "IGNORE")

    root = ET.Element("testsuites")
    suite = ET.SubElement(
        root,
        "testsuite",
        attrib={
            "name": "Unity",
            "tests": str(len(results)),
            "failures": str(failed),
            "skipped": str(skipped),
            "errors": "0",
        },
    )

    for r in results:
        tc = ET.SubElement(
            suite,
            "testcase",
            attrib={
                "name": r["name"],
                "classname": r["file"],
                "file": r["file"],
                "line": r["line"],
            },
        )
        if r["status"] == "FAIL":
            msg = r["message"] or f"Assertion failed at {r['file']}:{r['line']}"
            failure = ET.SubElement(
                tc,
                "failure",
                attrib={"message": msg, "type": "AssertionError"},
            )
            failure.text = f"{r['file']}:{r['line']}: {r['name']}: {msg}"
        elif r["status"] == "IGNORE":
            ET.SubElement(
                tc,
                "skipped",
                attrib={"message": r["message"] or "Ignored"},
            )

    tree = ET.ElementTree(root)
    ET.indent(tree, space="  ")
    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    print(
        f"JUnit XML written to {out_path} "
        f"(total={len(results)}, passed={passed}, failed={failed}, skipped={skipped})"
    )


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: unity_to_junit.py <fvp_test.log> [fvp_test.xml]", file=sys.stderr)
        return 2

    log_path = Path(sys.argv[1])
    out_path = Path(sys.argv[2]) if len(sys.argv) >= 3 else log_path.with_suffix(".xml")
    if not log_path.is_file():
        print(f"Error: log file not found: {log_path}", file=sys.stderr)
        return 1

    repo_root = Path(os.environ.get("GITHUB_WORKSPACE", Path.cwd()))
    results = parse_unity_log(log_path, repo_root)
    if not results:
        print(f"Error: no Unity test results found in {log_path}", file=sys.stderr)
        return 1

    build_junit_xml(results, out_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())