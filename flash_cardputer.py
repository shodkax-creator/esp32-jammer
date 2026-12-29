"""Install a local build or the packaged ESP32-JAMMER image on a Cardputer ADV."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys


def run_logged():
    # Keep the console visible while also saving child process diagnostics.
    cmd = [sys.executable, "-X", "utf8", "-u", str(Path(__file__).resolve()), *sys.argv[2:]]
    filename = "flash-ready.log" if "--ready" in cmd else "flash.log"
    with Path(__file__).with_name(filename).open("wb") as log:
        with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
            for block in iter(lambda: child.stdout.read1(8192), b""):
                log.write(block)
                log.flush()
                sys.stdout.buffer.write(block)
                sys.stdout.buffer.flush()
            return child.wait()


if __name__ == "__main__" and sys.argv[1:2] == ["--log"]:
    sys.exit(run_logged())


import esptool
from esptool.bin_image import LoadFirmwareImage
from serial.tools.list_ports import comports

HERE = Path(__file__).resolve().parent
OUT = HERE / "build_arduino/out"
APP = 0x10000
CAPACITY = 0x300000
TABLE = 0x8000
CHUNK = 0x20000


def check(ok, message):
    if not ok:
        raise ValueError(message)


def select_card():
    ports = [p for p in comports() if (p.vid, p.pid) == (0x303A, 0x1001)]
    check(len(ports) == 1, "Connect exactly one Cardputer ADV over USB.")
    p = ports[0]
    serial = (p.serial_number or "").replace(":", "").replace("-", "").lower()
    check(len(serial) == 12 and len(bytes.fromhex(serial)) == 6, "Unknown USB device identity.")
    return p.device, serial


def check_images(app, table, elf_digest):
    image = LoadFirmwareImage("esp32s3", app)
    check(image.chip_id == 9 and image.checksum == image.calculate_checksum()
          and image.append_digest and image.calc_digest == image.stored_digest,
          "ESP32-S3 application integrity check failed.")
    check(len(app) <= CAPACITY and b"ESP32-JAMMER" in app and b"White noise" in app,
          "Unexpected application. Only the ESP32-JAMMER application can be installed.")
    check(elf_digest == app[0xb0:0xd0], "BIN/ELF build mismatch.")
    check(len(table) == 0xc00, "Invalid partition table length.")
    apps = []
    for off in range(0, len(table), 32):
        magic, kind, sub, start, size, label, flags = struct.unpack_from("<HBBII16sI", table, off)
        if magic == 0xebeb:
            check(hashlib.md5(table[:off]).digest() == table[off+16:off+32],
                  "Invalid partition table checksum.")
            break
        check(magic == 0x50aa, "Invalid partition record.")
        if kind == 0:
            apps.append((sub, start, size, label.rstrip(b"\0"), flags))
        else:
            check(start + size <= APP or start >= APP + CAPACITY, "Overlapping partition.")
    else:
        raise ValueError("Missing partition table checksum.")
    check(apps == [(0x10, APP, CAPACITY, b"app0", 0)], "Expected the huge_app layout.")


def install(esp, app, table, backup_dir):
    check(esptool.detect_flash_size(esp) == "8MB", "Unexpected flash size.")
    actual = esptool.read_flash(esp, TABLE, len(table), no_progress=True)
    check(actual == table, "Partition layout differs. Flash left untouched.")
    # Short reads avoid losing a long transfer to a single serial timeout.
    print("Reading current app0 (3 MiB)...", flush=True)
    backup = bytearray()
    for pos in range(0, CAPACITY, CHUNK):
        chunk = esptool.read_flash(esp, APP+pos, CHUNK, no_progress=True)
        check(chunk is not None and len(chunk) == CHUNK, "Backup read incomplete.")
        backup.extend(chunk)
        if len(backup) % 0x80000 == 0:
            print(f"Backup {len(backup)//1024}/{CAPACITY//1024} KiB", flush=True)
    backup_dir.mkdir(parents=True, exist_ok=True)
    backup_file = backup_dir / datetime.now().strftime("app0-0x10000-%Y%m%d-%H%M%S-%f.bin")
    with backup_file.open("xb") as f:
        f.write(backup)
    check(backup_file.read_bytes() == backup, "Failed to save backup.")
    esptool.verify_flash(esp, [(APP, bytes(backup))])
    print("Verified app backup:", backup_file, flush=True)
    if backup[:len(app)] == app:
        print("Current firmware already matches the build.")
        return
    print("Writing ESP32-JAMMER app0 only...", flush=True)
    esptool.write_flash(esp, [(APP, app)], compress=True)
    esptool.verify_flash(esp, [(APP, app)])
    print("APP VERIFIED", flush=True)


def packaged_images(folder):
    hashes = json.loads((folder/"checksums.json").read_text(encoding="utf-8"))
    app = (folder/"ESP32-JAMMER.app.bin").read_bytes()
    table = (folder/"ESP32-JAMMER.partitions.bin").read_bytes()
    check(hashlib.sha256(app).hexdigest() == hashes["application_sha256"] and
          hashlib.sha256(table).hexdigest() == hashes["partitions_sha256"],
          "Packaged firmware checksum mismatch.")
    return app, table, bytes.fromhex(hashes["elf_sha256"])


def build_images():
    build = subprocess.run([sys.executable, "-X", "utf8", "-u", str(HERE/"build_windows.py")],
                           cwd=HERE)
    if build.returncode:
        sys.exit("Сборка остановилась. Запись на плату не начиналась.")
    app = (OUT/"ESP32JAMMER.ino.bin").read_bytes()
    table = (OUT/"ESP32JAMMER.ino.partitions.bin").read_bytes()
    return app, table, hashlib.sha256((OUT/"ESP32JAMMER.ino.elf").read_bytes()).digest()


def main(ready=False):
    port, serial = select_card()
    mode = "Готовый образ ESP32-JAMMER" if ready else "Сборка ESP32-JAMMER"
    print(f"1/3  Cardputer ADV, {port}. {mode}", flush=True)
    app, table, elf_digest = packaged_images(HERE/"firmware") if ready else build_images()
    print("2/3  Проверка приложения и платы", flush=True)
    check_images(app, table, elf_digest)
    print("Application SHA256", hashlib.sha256(app).hexdigest(), flush=True)
    check((port, serial) == select_card(), "Connected board changed during build.")
    with esptool.detect_chip(port, connect_attempts=3) as rom:
        check(rom.CHIP_NAME == "ESP32-S3" and not rom.secure_download_mode,
              "Expected an ESP32-S3 in normal download mode.")
        check(not rom.get_secure_boot_enabled() and not rom.get_flash_encryption_enabled(),
              "This build requires an unencrypted development board without secure boot.")
        check(bytes(rom.read_mac()).hex() == serial, "USB and chip identity mismatch.")
        esp = esptool.run_stub(rom)
        try:
            esptool.attach_flash(esp)
            print("3/3  Проверка разметки, резервная копия и запись app0", flush=True)
            install(esp, app, table, HERE/"backups")
        finally:
            esptool.reset_chip(esp)
    print("DONE. Check the ESP32-JAMMER screen on the board.", flush=True)


if __name__ == "__main__":
    try:
        check(sys.argv[1:] in ([], ["--ready"]), "Expected no arguments or --ready.")
        main(ready=bool(sys.argv[1:]))
    except Exception as exc:
        sys.exit(f"ESP32-JAMMER installation failed: {exc}")
