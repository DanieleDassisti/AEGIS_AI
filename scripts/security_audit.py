#!/usr/bin/env python3
"""Standalone OPSEC pre-push security audit scanner for AEGIS-AI."""

from __future__ import annotations

import getpass
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Iterable, List, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent

IGNORED_DIRS = {
    ".git",
    ".venv",
    "venv",
    ".uv",
    "__pycache__",
    ".pytest_cache",
    "build",
    ".vscode",
    ".idea",
}

IGNORED_SUFFIXES = {
    ".dll",
    ".so",
    ".dylib",
    ".o",
    ".obj",
    ".exe",
    ".a",
    ".lib",
    ".exp",
    ".pyc",
    ".pyo",
    ".png",
    ".jpg",
    ".jpeg",
    ".pdf",
}

PLACEHOLDER_VALUES = {
    "your_api_key_here",
    "your_key_here",
    "your_token_here",
    "changeme",
    "placeholder",
    "dummy",
    "example",
    "replace_me",
    "none",
    "",
}

# Construct patterns dynamically so the scanner source itself never triggers literal matches.
PATH_PATTERNS: Tuple[Tuple[str, re.Pattern[str]], ...] = (
    ("ABSOLUTE_LINUX_HOME_PATH", re.compile("/" + "home/")),
    ("ABSOLUTE_MACOS_USERS_PATH", re.compile("/" + "Users/")),
    ("ABSOLUTE_WINDOWS_USERS_PATH", re.compile(r"C:\\+" + r"Users\\+", re.IGNORECASE)),
    ("ABSOLUTE_WINDOWS_USERS_FWD", re.compile("C:/" + "Users/", re.IGNORECASE)),
    ("ABSOLUTE_WSL_MNT_PATH", re.compile("/" + "mnt/[a-zA-Z]/")),
)

SECRET_PATTERNS: Tuple[Tuple[str, re.Pattern[str]], ...] = (
    ("OPENAI_STYLE_KEY", re.compile(r"\b" + "sk" + r"-[A-Za-z0-9_-]{8,}")),
    ("GITHUB_TOKEN", re.compile("ghp" + r"_[A-Za-z0-9]{10,}")),
    ("GOOGLE_API_KEY", re.compile("AI" + "za[0-9A-Za-z_-]{10,}")),
    ("BEARER_TOKEN", re.compile("Bear" + "er [A-Za-z0-9._-]{8,}")),
    ("API_KEY_ASSIGNMENT", re.compile("API_KEY" + r"\s*=\s*([^\s#\"']+|\"[^\"]*\"|'[^']*')")),
    (
        "EXPORTED_ENV_SECRET",
        re.compile(
            r"(?:^|\s)(?:export\s+|\$env:|set\s+)([A-Z0-9_]*(?:KEY|TOKEN|SECRET|PASSWORD|PASSWD|CREDENTIAL)[A-Z0-9_]*)\s*=\s*([^\s#]+)",
            re.IGNORECASE,
        ),
    ),
)

SENSITIVE_ENV_NAME_RE = re.compile(r"(?:KEY|TOKEN|SECRET|PASSWORD|PASSWD|CREDENTIAL)", re.IGNORECASE)


def _iter_candidate_files(root: Path) -> List[Path]:
    """Return Git-tracked files when available, otherwise walk non-ignored repo files."""
    if (root / ".git").exists():
        try:
            proc = subprocess.run(
                ["git", "ls-files", "-z"],
                cwd=str(root),
                capture_output=True,
                check=False,
            )
            if proc.returncode == 0 and proc.stdout:
                tracked: List[Path] = []
                for rel_bytes in proc.stdout.split(b"\x00"):
                    if not rel_bytes:
                        continue
                    candidate = root / rel_bytes.decode("utf-8", errors="replace")
                    if candidate.is_file() and candidate.suffix.lower() not in IGNORED_SUFFIXES:
                        tracked.append(candidate)
                if tracked:
                    return tracked
        except OSError:
            pass

    files: List[Path] = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [
            d for d in dirnames if d not in IGNORED_DIRS and not d.startswith("cmake-build-")
        ]
        for filename in filenames:
            path = Path(dirpath) / filename
            if path.suffix.lower() in IGNORED_SUFFIXES:
                continue
            if path.name.startswith(".env") and path.name != ".env.example":
                continue
            files.append(path)
    return sorted(files)


def _collect_live_secret_values() -> List[Tuple[str, str]]:
    """Collect sensitive live environment variable values to detect accidental leaks."""
    leaked_checks: List[Tuple[str, str]] = []
    for name, val in os.environ.items():
        if SENSITIVE_ENV_NAME_RE.search(name) and len(val) >= 12:
            leaked_checks.append((name, val))
    return leaked_checks


def _is_allowed_placeholder_assignment(rel_path: str, captured_value: str) -> bool:
    if rel_path != ".env.example":
        return False
    cleaned = captured_value.strip().strip("\"'").lower()
    return cleaned in PLACEHOLDER_VALUES or (cleaned.startswith("<") and cleaned.endswith(">"))


def scan_files(root: Path) -> List[Tuple[str, int, str]]:
    """Scan all candidate files and return (relative_path, line_number, rule_name) findings."""
    findings: List[Tuple[str, int, str]] = []
    live_secrets = _collect_live_secret_values()

    try:
        current_user = getpass.getuser()
    except Exception:
        current_user = ""
    user_path_re = (
        re.compile(rf"(?:/|\\){re.escape(current_user)}(?:/|\\)")
        if current_user and len(current_user) >= 3
        else None
    )

    for file_path in _iter_candidate_files(root):
        rel_path = file_path.relative_to(root).as_posix()
        try:
            text = file_path.read_text(encoding="utf-8", errors="strict")
        except (UnicodeDecodeError, OSError):
            continue

        for line_no, line in enumerate(text.splitlines(), start=1):
            for rule_name, pattern in PATH_PATTERNS:
                if pattern.search(line):
                    findings.append((rel_path, line_no, rule_name))

            if user_path_re is not None and user_path_re.search(line):
                findings.append((rel_path, line_no, "LOCAL_USERNAME_IN_PATH"))

            for rule_name, pattern in SECRET_PATTERNS:
                match = pattern.search(line)
                if not match:
                    continue
                if rule_name in ("API_KEY_ASSIGNMENT", "EXPORTED_ENV_SECRET"):
                    val_group = match.group(match.lastindex or 1)
                    if _is_allowed_placeholder_assignment(rel_path, val_group):
                        continue
                findings.append((rel_path, line_no, rule_name))

            for env_name, env_val in live_secrets:
                if env_val in line:
                    findings.append((rel_path, line_no, f"LIVE_ENV_VALUE_LEAK:{env_name}"))

    return findings


def main(argv: Iterable[str] | None = None) -> int:
    _ = argv
    findings = scan_files(REPO_ROOT)
    if findings:
        print("OPSEC SECURITY AUDIT FAILED:")
        for rel_path, line_no, rule_name in findings:
            print(f"  {rel_path}:{line_no} [{rule_name}]")
        return 1

    tracked_count = len(_iter_candidate_files(REPO_ROOT))
    print(f"OPSEC SECURITY AUDIT PASSED: {tracked_count} file(s) scanned, 0 violations.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
