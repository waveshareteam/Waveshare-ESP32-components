import unittest
from unittest.mock import patch

import codex_review_scope as scope


REPO = "example/components"
BASE, HEAD, MERGE, OTHER = (c * 40 for c in "abcd")


def check(run_id, conclusion):
    return {"id": run_id, "name": "build", "conclusion": conclusion,
            "status": "completed" if conclusion else "in_progress",
            "html_url": f"https://github.com/{REPO}/runs/{run_id}"}


class ReviewChecksTests(unittest.TestCase):
    def summary(self, runs, *, reviewed=HEAD, second_parent=HEAD, merged=False):
        pr = {"head": {"sha": HEAD}, "base": {"sha": BASE}, "merge_commit_sha": MERGE,
              "state": "closed" if merged else "open", "merged": merged}
        responses = {f"repos/{REPO}/pulls/1": pr, f"repos/{REPO}/commits/{MERGE}":
                     {"parents": [{"sha": BASE}, {"sha": second_parent}]}}
        with patch.object(scope, "file_scope", return_value=("diff", set())), \
             patch.object(scope, "get_json", side_effect=responses.__getitem__), \
             patch.object(scope, "checks_at", side_effect=lambda repo, sha: runs[sha]):
            lines, state = scope.scope_lines(REPO, 1, reviewed)
        return "\n".join(lines), state

    def test_combines_distinct_runs_and_counts_a_shared_run_once(self):
        passed, failed = check(1, "success"), check(2, "failure")
        report, state = self.summary({HEAD: [passed], MERGE: [passed, failed]})
        self.assertEqual(state, "failed")
        self.assertIn("passed 1", report)
        self.assertIn("unsuccessful 1", report)
        for sha in (HEAD, MERGE):
            self.assertIn(f"/commit/{sha}/checks", report)
        for run in (passed, failed):
            self.assertEqual(report.count(run["html_url"]), 1)

    def test_pending_merge_run_blocks_a_passing_head(self):
        _, state = self.summary({HEAD: [check(1, "success")], MERGE: [check(2, None)]})
        self.assertEqual(state, "pending")

    def test_merge_only_checks_still_report_their_source(self):
        report, state = self.summary({HEAD: [], MERGE: [check(2, "success")]})
        self.assertEqual(state, "passed")
        self.assertIn(f"/commit/{MERGE}/checks", report)

    def test_does_not_borrow_unrelated_checks(self):
        for args in ({"reviewed": OTHER}, {"merged": True}, {"second_parent": OTHER}):
            with self.subTest(**args):
                sha = args.get("reviewed", HEAD)
                report, state = self.summary({sha: []}, **args)
                self.assertEqual(state, "unknown")
                self.assertNotIn(f"/commit/{MERGE}/checks", report)
