import os
import subprocess
import sys
import time
from pathlib import Path

PIO_PACKAGES = Path(os.environ["USERPROFILE"]) / ".platformio" / "packages"
OPENOCD_EXE = PIO_PACKAGES / "tool-openocd" / "bin" / "openocd.exe"
OPENOCD_SCRIPTS = PIO_PACKAGES / "tool-openocd" / "openocd" / "scripts"

# Prefer the Python-enabled GDB binary if PlatformIO bundled it
GDB_DIR = PIO_PACKAGES / "toolchain-gccarmnoneeabi" / "bin"
GDB_EXE = GDB_DIR / "arm-none-eabi-gdb-py.exe"
if not GDB_EXE.exists():
    GDB_EXE = GDB_DIR / "arm-none-eabi-gdb.exe"

ELF_PATH = Path(".pio/build/uno_r4_wifi/firmware.elf")
CFG_PATH = Path("uno_r4_wifi.cfg")
VERIFY_SCRIPT = Path("verify_hil.gdb")

def main():
    # 1. Build firmware with debug symbols via PlatformIO CLI
    pio_exe = Path(os.environ["USERPROFILE"]) / ".platformio" / "penv" / "Scripts" / "pio.exe"
    build = subprocess.run([str(pio_exe), "run", "-e", "uno_r4_wifi"])
    if build.returncode != 0:
        print("[HIL FAIL] PlatformIO build failed.")
        sys.exit(build.returncode)

    # 2. Start PlatformIO's OpenOCD server
    openocd_cmd = [
        str(OPENOCD_EXE),
        "-s", str(OPENOCD_SCRIPTS),
        "-f", str(CFG_PATH)
    ]
    openocd = subprocess.Popen(
        openocd_cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True
    )

    try:
        time.sleep(0.6)
        if openocd.poll() is not None:
            print(f"[HIL FAIL] OpenOCD exited early:\n{openocd.stderr.read()}")
            sys.exit(1)

        # 3. Run GDB batch verification
        gdb_cmd = [
            str(GDB_EXE),
            "-batch",
            "-x", str(VERIFY_SCRIPT),
            str(ELF_PATH)
        ]
        result = subprocess.run(gdb_cmd, timeout=15)
        sys.exit(result.returncode)

    except subprocess.TimeoutExpired:
        print("[HIL FAIL] GDB execution timed out (possible infinite loop or missed breakpoint).")
        sys.exit(124)
    finally:
        openocd.terminate()
        openocd.wait()

if __name__ == "__main__":
    main()
