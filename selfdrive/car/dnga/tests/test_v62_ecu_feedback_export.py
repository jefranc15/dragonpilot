import json
import unittest

from export_v62_ecu_feedback import PREFIX, parse_log_record


class V62FeedbackExportTests(unittest.TestCase):
  def test_extracts_compact_json_payload(self):
    payload = {"frame": 150, "v62_phase": "BRAKING", "sent_0x271_hex": "21000404c0000000"}
    record = json.dumps({"levelnum": 20, "msg": PREFIX + json.dumps(payload)})
    self.assertEqual(parse_log_record(record), payload)

  def test_ignores_unrelated_and_malformed_records(self):
    self.assertIsNone(parse_log_record(json.dumps({"msg": "other"})))
    self.assertIsNone(parse_log_record("not-json"))
    self.assertIsNone(parse_log_record(json.dumps({"msg": PREFIX + "{"})))


if __name__ == "__main__":
  unittest.main()
