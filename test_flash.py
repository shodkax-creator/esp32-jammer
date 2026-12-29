"""Offline installer tests. No real serial port is opened."""
import hashlib
import json
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from esptool.bin_image import ESP32S3FirmwareImage, ImageSegment
import flash_cardputer as d


def partition_table(start=d.APP):
    items = struct.pack("<HBBII16sI", 0x50aa, 0, 0x10, start, d.CAPACITY, b"app0", 0)
    md5 = b"\xeb\xeb" + b"\xff"*14 + hashlib.md5(items).digest()
    return (items + md5).ljust(0xc00, b"\xff")


def app_image(elf, label=b"ESP32-JAMMER White noise"):
    image = ESP32S3FirmwareImage()
    data = label.ljust(0x90, b"\0") + hashlib.sha256(elf).digest()
    payload = ImageSegment(0x3fc90000, data)
    payload.name = ".dram0.data"
    image.segments.append(payload)
    return image.save(None)


class TestFlash(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        mock = patch.object(d, "esptool")
        self.tool = mock.start()
        self.addCleanup(mock.stop)
        self.esp = object()
        self.table = partition_table()
        self.app = app_image(b"elf")
        self.flash = bytearray(b"\x5a")*(8 << 20)
        self.flash[d.TABLE:d.TABLE+len(self.table)] = self.table
        self.tool.detect_flash_size.return_value = "8MB"
        self.tool.read_flash.side_effect = self.read
        self.tool.write_flash.side_effect = self.write
        self.tool.verify_flash.side_effect = self.verify

    def read(self, esp, pos, size, **kwargs):
        self.assertIs(esp, self.esp)
        return bytes(self.flash[pos:pos+size])

    def write(self, esp, images, **kwargs):
        self.assertIs(esp, self.esp)
        self.assertEqual(images, [(d.APP, self.app)])
        self.assertEqual(self.tool.verify_flash.call_count, 1)
        backup, = self.directory.glob("*.bin")
        self.assertEqual(backup.read_bytes(), self.flash[d.APP:d.APP+d.CAPACITY])
        for pos, data in images:
            self.flash[pos:pos+len(data)] = data

    def verify(self, esp, images):
        for pos, data in images:
            self.assertEqual(self.read(esp, pos, len(data)), data)

    def install(self):
        d.install(self.esp, self.app, self.table, self.directory)

    def test_write_only_app(self):
        expected = self.flash.copy()
        expected[d.APP:d.APP+len(self.app)] = self.app
        self.install()
        self.assertEqual(self.flash, expected)
        self.assertEqual(self.tool.verify_flash.call_count, 2)
        self.tool.write_flash.assert_called_once()

    def test_skip_identical(self):
        self.flash[d.APP:d.APP+len(self.app)] = self.app
        self.install()
        self.tool.write_flash.assert_not_called()

    def test_wrong_layout(self):
        self.flash[d.TABLE] ^= 1
        with self.assertRaisesRegex(ValueError, "layout differs"):
            self.install()
        self.tool.write_flash.assert_not_called()

    def test_wrong_size(self):
        self.tool.detect_flash_size.return_value = "4MB"
        with self.assertRaisesRegex(ValueError, "flash size"):
            self.install()
        self.tool.write_flash.assert_not_called()

    def test_short_backup(self):
        self.tool.read_flash.side_effect = [self.table, b""]
        with self.assertRaisesRegex(ValueError, "incomplete"):
            self.install()
        self.tool.write_flash.assert_not_called()

    def test_bad_backup(self):
        self.tool.verify_flash.side_effect = ValueError("Digest mismatch")
        with self.assertRaisesRegex(ValueError, "Digest mismatch"):
            self.install()
        self.tool.write_flash.assert_not_called()

    def test_image_selection(self):
        d.check_images(self.app, self.table, hashlib.sha256(b"elf").digest())
        for app, table, elf in (
            (self.app, self.table, b"wrong elf"),
            (app_image(b"elf", b"Scanner"), self.table, b"elf"),
            (self.app, partition_table(d.APP+4096), b"elf"),
            (self.app, self.table[:48]+bytes(16)+self.table[64:], b"elf"),
            (self.app[:-1] + bytes([self.app[-1] ^ 1]), self.table, b"elf")
        ):
            with self.assertRaises(ValueError):
                d.check_images(app, table, hashlib.sha256(elf).digest())

    def test_prebuilt_validation(self):
        names = ("ESP32-JAMMER.app.bin", "ESP32-JAMMER.partitions.bin")
        hashes = dict(application_sha256=hashlib.sha256(self.app).hexdigest(),
                      partitions_sha256=hashlib.sha256(self.table).hexdigest(),
                      elf_sha256=hashlib.sha256(b"elf").hexdigest())
        (self.directory/"checksums.json").write_text(json.dumps(hashes), encoding="utf-8")
        for name, data in zip(names, (self.app, self.table)):
            (self.directory/name).write_bytes(data)
        d.check_images(*d.packaged_images(self.directory))
        for name in names:
            path = self.directory/name
            data = path.read_bytes()
            path.write_bytes(data[:-1])
            with self.assertRaisesRegex(ValueError, "checksum mismatch"):
                d.packaged_images(self.directory)
            path.write_bytes(data)

    def test_changed_card_before_install(self):
        with patch.object(d, "select_card", side_effect=[("COM3", "a"), ("COM3", "b")]), \
                patch.object(d, "packaged_images", return_value=(
                    self.app, self.table, hashlib.sha256(b"elf").digest())), \
                patch.object(d, "build_images") as builder:
            with self.assertRaisesRegex(ValueError, "board changed"):
                d.main(ready=True)
            builder.assert_not_called()
            self.tool.detect_chip.assert_not_called()

    def test_select_one(self):
        card = SimpleNamespace(vid=0x303a, pid=0x1001, device="COM7",
                               serial_number="01:23:45:67:89:AB")
        with patch.object(d, "comports") as ports:
            ports.return_value = [card]
            self.assertEqual(d.select_card(), ("COM7", "0123456789ab"))
            for ports.return_value in ([], [card, card]):
                with self.assertRaises(ValueError):
                    d.select_card()


if __name__ == "__main__":
    unittest.main()
