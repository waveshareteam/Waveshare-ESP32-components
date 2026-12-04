"""Build bilingual, commit-specific evidence from GitHub files and check runs."""

from collections import Counter
import re

from codex_review_source import get_json, get_pages


SUMMARY_JOBS = {"Identify Codex review receipt", "Publish bilingual review summary"}
UNSUCCESSFUL = {"action_required", "cancelled", "failure", "stale", "startup_failure", "timed_out"}


def code_span(value: str) -> str:
    value = " ".join(value.split())[:200]
    fence = "`" * (1 + max((len(run) for run in re.findall(r"`+", value)), default=0))
    return f"{fence} {value} {fence}"


def component_dir(path):
    parts = path.split("/")
    if parts[0] in {"bsp", "lora", "sensor"} and len(parts) >= 3:
        return "/".join(parts[:2])
    if parts[0] == "display" and len(parts) >= 4:
        return "/".join(parts[:3])
    return None


def file_scope(repo, number, pr, sha):
    """Pin the comparison to immutable commits, including for superseded PR heads."""
    base = pr["base"]["sha"]
    comparison = f"{base}...{sha}"
    diff_url = f"https://github.com/{repo}/compare/{comparison}"
    # GitHub includes at most 300 files on the first comparison page.
    files = get_json(f"repos/{repo}/compare/{comparison}?per_page=1")["files"]
    partial = len(files) >= 300
    if (partial or pr["merged"]) and pr["head"]["sha"] == sha:
        pr_path = f"repos/{repo}/pulls/{number}"
        all_files = get_pages(f"{pr_path}/files?per_page=100")
        current = get_json(pr_path)
        if current["head"]["sha"] == sha and current["base"]["sha"] == base:
            files = all_files
            partial = len(files) < current["changed_files"]
            diff_url = f"https://github.com/{repo}/pull/{number}/files"
    paths = [item["filename"] for item in files]
    count = f"{len(paths)}+" if partial else str(len(paths))
    examples = ", ".join(code_span(path) for path in paths[:6])
    if len(paths) > 6 or partial:
        examples += ", …"
    line = f"- [变更范围 / Diff scope]({diff_url}) · {count} 个文件 / files"
    if examples:
        line += " · " + examples
    components = set()
    for item in files:
        for path in (item["filename"], item.get("previous_filename", "")):
            if component := component_dir(path):
                components.add(component)
    if components:
        shown = ", ".join(code_span(component) for component in sorted(components)[:5])
        line += f"\n  - 涉及组件 / Changed components · {shown}" + (" …" if len(components) > 5 else "")
    return line, components


def checks_at(repo, sha):
    checks = get_pages(f"repos/{repo}/commits/{sha}/check-runs?filter=latest&per_page=100", key="check_runs")
    return [check for check in checks if not (
        (check.get("app") or {}).get("slug") == "github-actions" and check["name"] in SUMMARY_JOBS
    )]


def scope_lines(repo: str, number: int, sha: str) -> tuple[list[str], str]:
    pr = get_json(f"repos/{repo}/pulls/{number}")
    diff, components = file_scope(repo, number, pr, sha)
    checks = checks_at(repo, sha)
    checks_link = f"[提交检查 / Commit checks](https://github.com/{repo}/commit/{sha}/checks)"
    merge = pr.get("merge_commit_sha")
    # Only an open PR exposes a test merge here. After merge this SHA can carry master push checks.
    if merge and sha == pr["head"]["sha"] and pr["state"] == "open":
        parents = get_json(f"repos/{repo}/commits/{merge}")["parents"]
        if len(parents) == 2 and parents[1]["sha"] == sha:
            merge_checks = checks_at(repo, merge)
            if merge_checks:
                merge_link = f"[合并提交检查 / Merge-commit checks](https://github.com/{repo}/commit/{merge}/checks)"
                checks_link = f"{checks_link} · {merge_link}" if checks else merge_link
                checks = list({run["id"]: run for run in [*checks, *merge_checks]}.values())
    if not checks:
        return [diff, f"- {checks_link} · 未找到检查记录 / No check runs reported."], "unknown"

    counts = Counter("pending" if check["status"] != "completed" else check["conclusion"] for check in checks)
    failed = sum(counts[key] for key in UNSUCCESSFUL)
    pending, passed = counts["pending"], counts["success"]
    other = len(checks) - failed - pending - passed
    line = (f"- {checks_link} · 通过 / passed {passed} · "
            f"失败或中止 / unsuccessful {failed} · 等待中 / pending {pending}")
    if other:
        line += f" · 跳过或其他 / skipped or other {other}"
    state = "failed" if failed else "pending" if pending else "passed" if passed else "unknown"

    def order(check):
        name = check["name"]
        matrix = re.fullmatch(r"build-components \(([^,]+), [^)]+\)", name)
        relevant = matrix is not None and matrix[1] in components
        return (check["conclusion"] not in UNSUCCESSFUL, not relevant, name)

    links = []
    for check in sorted(checks, key=order)[:6]:
        text = code_span(check["name"])
        url = check.get("html_url") or ""
        if re.fullmatch(re.escape(f"https://github.com/{repo}") + r"/(?:actions/runs/\d+/job/\d+|runs/\d+)", url):
            text = f"[{text}]({url})"
        links.append(f"{text} ({check['conclusion'] or check['status']})")
    return [diff, line, "  - 作业记录 / Check records · " + ", ".join(links)], state
