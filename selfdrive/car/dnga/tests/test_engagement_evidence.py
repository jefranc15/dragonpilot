#!/usr/bin/env python3
import unittest
from selfdrive.car.dnga.tests.export_engagement_evidence import describe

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
    self.assertEqual(describe(0,0x208,bytes([0x20,0,0,0,0,0]))[2],"not_verified")
  def test_signed_driver(self):
    self.assertEqual(describe(0,0xA4,bytes([0,3,255,192,0,0,0,0]))[1],"-1")
  def test_pedal(self):
    self.assertEqual(describe(1,0x277,bytes([0,1,2,0,0,0,0,0]))[1],"258")

if __name__=="__main__":
  unittest.main()
