"""Exercise the real launcher preflight with an inert ROS CLI; never launch nodes."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


SOURCE = (Path(__file__).resolve().parents[2] / 'polarbear_adapt/start.sh').read_text()
PREFLIGHT = SOURCE.split('else\n', 1)[1].split('\nfi\n', 1)[0]
MOCK = r'''
set -eo pipefail
ros2() {
  count=$(cat "$CASE_DIR/count")
  count=$((count+1)); printf '%s' "$count" > "$CASE_DIR/count"
  [[ "$CASE" != cli_error ]] || return 7
  printf '/single_bottom_driver\n'
  if [[ "$CASE" == preview || "$CASE" == delayed_preview && "$count" -gt 1 ]]; then
    printf '/pb_level_bridge\n'
  fi
  if [[ "$CASE" != missing && ( "$CASE" != delayed && "$CASE" != delayed_preview || "$count" -gt 1 ) ]]; then
    printf '/single/bottom_upright_lio\n'
  fi
}
'''


class MappingPreflight(unittest.TestCase):
    def run_case(self, case):
        with tempfile.TemporaryDirectory() as directory:
            counter = Path(directory) / 'count'
            counter.write_text('0')
            result = subprocess.run(
                ['bash', '-c', MOCK + PREFLIGHT + '\necho preflight_passed'],
                env=dict(os.environ, CASE=case, CASE_DIR=directory),
                capture_output=True, text=True, timeout=5)
            return result, int(counter.read_text())

    def test_first_discovery_miss_is_rechecked(self):
        result, calls = self.run_case('delayed')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(calls, 2)

    def test_healthy_lio_needs_only_one_discovery(self):
        result, calls = self.run_case('healthy')
        self.assertEqual(result.returncode, 0)
        self.assertEqual(calls, 1)

    def test_missing_lio_still_fails_after_bounded_discovery(self):
        result, calls = self.run_case('missing')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Bottom LIO must already be running', result.stderr)
        self.assertNotIn('preflight_passed', result.stdout)
        self.assertEqual(calls, 3)

    def test_existing_preview_is_still_rejected(self):
        result, calls = self.run_case('preview')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Existing preview active', result.stderr)
        self.assertEqual(calls, 1)

    def test_preview_discovered_on_retry_is_also_rejected(self):
        result, calls = self.run_case('delayed_preview')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Existing preview active', result.stderr)
        self.assertEqual(calls, 2)

    def test_cli_error_is_not_treated_as_a_healthy_graph(self):
        result, calls = self.run_case('cli_error')
        self.assertEqual(result.returncode, 7)
        self.assertNotIn('preflight_passed', result.stdout)
        self.assertEqual(calls, 1)


if __name__ == '__main__':
    unittest.main()
