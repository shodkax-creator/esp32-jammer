"""Build the Cardputer ADV sketch using an installed Arduino-ESP32 4.0.0 SDK."""
import argparse
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
NOMODEM = PROJECT / "upstream/nomodem/components/common"
ESP_SDR = PROJECT / "upstream/esp-sdr/main/common"
FQBN = "esp32:esp32:m5stack_cardputer:PartitionScheme=huge_app"


def check_archive(archive):
    """Check the archive index and ELF architecture before giving it to the linker."""
    with archive.open("rb") as f:
        hdr = f.read(68)
        if not hdr.startswith(b"!<arch>\n/ "):
            raise ValueError(f"{archive} is not an indexed GNU archive")
        table = f.read(int(hdr[56:66]))
        count = struct.unpack_from(">I", table)[0]
        names = table[4 + 4*count:].split(b"\0")
        for name in (b"force_txon_mode", b"force_rx_gain", b"force_tx_gain"):
            if name not in names:
                raise ValueError(f"{archive} does not export {name!r}")
            offset = struct.unpack_from(">I", table, 4 + 4*names.index(name))[0]
            f.seek(offset + 60)
            obj = f.read(20)
            if obj[:6] != b"\x7fELF\x01\x01" or obj[18:20] != b"\x5e\x00":
                raise ValueError(f"{archive} is not for 32-bit Xtensa")


def stage(work):
    sketch = work / "ESP32JAMMER"
    sketch.mkdir(exist_ok=True, parents=True)
    (sketch / "ESP32JAMMER.ino").write_text(
        '#include <M5Unified.h>\nvoid jammerSetup();\n'
        'void setup() { jammerSetup(); }\n'
        'void loop() { delay(1000); }\n', encoding="ascii")
    for source in (HERE/"main/main.cpp", HERE/"main/modem.hpp",
                   NOMODEM/"sdr_os/sdr_os.c", ESP_SDR/"rx_bandwidth.h",
                   NOMODEM/"esp_sdr/radio_guard.ld",
                   PROJECT/"upstream/nomodem/third_party/esp-sdr/rx_lo.h",
                   PROJECT/"upstream/nomodem/third_party/esp-sdr/rx_tuning.h",
                   *(NOMODEM/"esp_sdr/src").glob("*.[ch]"),
                   *(NOMODEM/"sdr_os/include").glob("*.h")):
        shutil.copy2(source, sketch / source.name)
    shutil.copytree(NOMODEM/"esp_sdr/include/esp_sdr", sketch/"esp_sdr", dirs_exist_ok=True)
    # Keep the DSP and bank transfer loops optimized.
    (sketch/"build_opt.h").write_text("-O3\n", encoding="ascii")
    return sketch


def compile_sketch(cmd, work):
    start = time.monotonic()
    print("Компиляция ESP32-S3. Первая сборка может занять несколько минут.", flush=True)
    with subprocess.Popen(cmd) as job:
        while True:
            try:
                status = job.wait(timeout=6)
                break
            except subprocess.TimeoutExpired:
                elapsed = int(time.monotonic() - start)
                count = sum(1 for _ in (work/"out").rglob("*.o"))
                progress = f"объектных файлов в папке сборки {count}" if count else "проверка зависимостей и заголовков"
                print(f"[{elapsed} с] arduino-cli работает, {progress}", flush=True)
    if status:
        code = status & 0xFFFFFFFF
        if code == 0xC000013A:
            raise ValueError("arduino-cli interrupted (Ctrl+C, 0xC000013A).")
        raise ValueError(f"arduino-cli exited with code {status} (0x{code:08X}). Log: {work/'arduino-cli.log'}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rf", type=Path, help="ESP32-S3 librftest.a for IDF 6.1.1")
    parser.add_argument("--data", type=Path, default=Path.home()/"AppData/Local/Arduino15")
    parser.add_argument("--user", type=Path, default=Path.home()/"Documents/Arduino")
    local = PROJECT/"bin/arduino-cli.exe"
    parser.add_argument("--cli", default=str(local) if local.is_file() else "arduino-cli")
    args = parser.parse_args()
    if not args.rf:
        for folder in (HERE/"vendor", HERE, PROJECT, Path.home()/"Downloads"):
            matches = [p for p in (folder/"librftest.a", folder/"librftest(1).a",
                                   folder/"librftest (1).a") if p.is_file()]
            if len(matches) > 1:
                raise ValueError(f"Multiple RF archives in {folder}. Select one with --rf.")
            if matches:
                args.rf = matches[0]
                break
    if not args.rf:
        raise ValueError("Supply the ESP32-S3 archive with --rf or put librftest.a in ESP32-JAMMER/vendor")
    check_archive(args.rf)
    print("Selected Xtensa archive:", args.rf, flush=True)
    core = args.data/"packages/esp32/hardware/esp32/4.0.0"
    if not (core/"platform.txt").is_file():
        raise ValueError(f"Arduino ESP32 4.0.0 not found at {core}")
    work = HERE/"build_arduino"
    sketch = stage(work)
    config = work/"cli.yaml"
    config.write_text(
        "directories:\n"
        f"  data: {args.data.resolve().as_posix()}\n"
        f"  user: {args.user.resolve().as_posix()}\n", encoding="utf-8")
    cmd = [args.cli, "--config-file", str(config), "--log-file", str(work/"arduino-cli.log"),
           "--log-level", "debug", "compile", "--jobs", "4",
           "--fqbn", FQBN, "--build-path", str(work/"out"),
           "--build-property", f'build.extra_libs="{args.rf.resolve().as_posix()}"',
           "--build-property", f'compiler.c.elf.extra_flags="-T{(sketch/"radio_guard.ld").as_posix()}"',
           str(sketch)]
    compile_sketch(cmd, work)
    merged = work/"out/ESP32JAMMER.ino.merged.bin"
    if not merged.is_file():
        raise ValueError("No merged binary from arduino-cli")
    print("Built", merged)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, struct.error) as err:
        sys.exit(f"Build failed: {err}")
