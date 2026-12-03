#!/usr/bin/env python3
import unittest
from selfdrive.car.dnga.tests.export_engagement_evidence import describe, observed_integrity

class EvidenceTests(unittest.TestCase):
  def test_camera_fixture(self):
    data=bytearray(8)
    data[1]=0x22
    data[6]=0x40
    data[7]=(0x273+10+sum(data[:-1]))&255
    self.assertEqual(describe(2,0x273,data)[2],"known_decoder_pass")
    data[7]^=1
    self.assertEqual(describe(2,0x273,data)[2],"invalid")
  def test_bus_and_length(self):
    self.assertEqual(describe(1,0x208,bytes(6))[0],"raw_only")
    self.assertEqual(describe(0,0x208,bytes(5))[2],"invalid_length")
  def test_button_unverified(self):
    self.assertEqual(describe(0,0x208,bytes([0x20,0,0,0,0,0]))[2],"observed_checksum_fail")
    self.assertEqual(describe(0,0x207,bytes(6))[2],"not_verified")
  def test_signed_driver(self):
    self.assertEqual(describe(0,0xA4,bytes([0,3,255,192,0,0,0,0]))[1],"-1")
  def test_stock_log_integrity_fixtures(self):
    fixtures = [
      (0x208, "2000000f003f"), (0x208, "000000000010"),
      (0xA1, "2000000017660147"), (0xA4, "0003ff800f001956"),
      (0x277, "0001170000000099"), (0x273, "4b2a1a29400040b5"),
      (0x274, "00000840140002dc"), (0x1A0, "40c81502a04000a8"),
      (0x1AB, "081a800000400096"), (0x1D0, "000340400000005c"),
      (0x271, "0001000000c8185c"),
    ]
    for addr, raw in fixtures:
      data = bytearray.fromhex(raw)
      self.assertEqual(observed_integrity(addr, data), "observed_checksum_pass")
      data[-1] ^= 1
      self.assertEqual(observed_integrity(addr, data), "observed_checksum_fail")
      self.assertEqual(observed_integrity(addr, data[:-1]), "invalid_length")

  def test_pedal(self):
    self.assertEqual(describe(1,0x277,bytes([0,1,2,0,0,0,0,0]))[1],"258")

if __name__=="__main__":
  unittest.main()
