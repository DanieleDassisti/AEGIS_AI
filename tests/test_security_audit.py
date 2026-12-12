"""Negative and positive tests for the OPSEC pre-push security audit scanner."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scripts.security_audit import scan_files


def _assert_flagged(tmp_path: Path, filename: str, content: str, expected_rule: str) -> None:
    target = tmp_path / filename
    target.write_text(content, encoding="utf-8")
    findings = scan_files(tmp_path)
    assert any(f == filename and line == 2 and rule == expected_rule for f, line, rule in findings), (
        f"Expected ({filename}, 2, {expected_rule}) in {findings}"
    )
    target.unlink()


def test_security_audit_detects_all_prohibited_patterns(tmp_path: Path) -> None:
    # Construct payloads dynamically so this test file never stores literal sensitive patterns.
    cases = [
        ("bad_linux.py", "# ok\np = '/" + "home/pilot/data'\n", "ABSOLUTE_LINUX_HOME_PATH"),
        ("bad_macos.py", "# ok\np = '/" + "Users/pilot/data'\n", "ABSOLUTE_MACOS_USERS_PATH"),
        ("bad_win.py", "# ok\np = 'C:\\" + "Users\\pilot\\data'\n", "ABSOLUTE_WINDOWS_USERS_PATH"),
        ("bad_wsl.py", "# ok\np = '/" + "mnt/c/data'\n", "ABSOLUTE_WSL_MNT_PATH"),
        ("bad_sk.py", "# ok\nk = '" + "sk" + "-1234567890abcdef'\n", "OPENAI_STYLE_KEY"),
        ("bad_ghp.py", "# ok\nk = '" + "ghp" + "_1234567890abcdef'\n", "GITHUB_TOKEN"),
        ("bad_aiza.py", "# ok\nk = '" + "AI" + "zaSyAbCdEfGhIjKl'\n", "GOOGLE_API_KEY"),
        ("bad_bearer.py", "# ok\nh = '" + "Bear" + "er abcdef123456'\n", "BEARER_TOKEN"),
        ("bad_assign.py", "# ok\nTELEMETRY_API_" + "KEY=real_secret_value_123\n", "API_KEY_ASSIGNMENT"),
        ("bad_export.sh", "# ok\nexport MY_SECRET_TOKEN=real_secret_123\n", "EXPORTED_ENV_SECRET"),
    ]
    for filename, payload, expected_rule in cases:
        _assert_flagged(tmp_path, filename, payload, expected_rule)


def test_security_audit_allows_env_example_placeholder(tmp_path: Path) -> None:
    env_ex = tmp_path / ".env.example"
    env_ex.write_text("TELEMETRY_API_" + "KEY=your_api_key_here\n", encoding="utf-8")
    assert scan_files(tmp_path) == []


def test_security_audit_cli_passes_on_clean_repo() -> None:
    # Run scripts/security_audit.py against the clean repo and verify exit code 0
    proc = subprocess.run(
        [sys.executable, str(REPO_ROOT / "scripts" / "security_audit.py")],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0
    assert "PASSED" in proc.stdout
