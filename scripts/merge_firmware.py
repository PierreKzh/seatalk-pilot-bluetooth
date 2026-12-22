# PlatformIO post-build step: writes <build dir>/firmware-merged.bin, a single image holding the
# bootloader, partition table, boot_app0 and the application. Flash it at offset 0x0, e.g. with
#   esptool.py --chip esp32c3 write_flash 0x0 firmware-merged.bin
# or with a browser flasher such as https://espressif.github.io/esptool-js/
Import("env")  # noqa: F821  (provided by PlatformIO)


def merge_bin(source, target, env):
    build_dir = env.subst("$BUILD_DIR")
    out = f"{build_dir}/firmware-merged.bin"
    images = []
    for offset, path in env.get("FLASH_EXTRA_IMAGES", []):
        images += [offset, env.subst(path)]
    images += [env.subst("$ESP32_APP_OFFSET"), f"{build_dir}/{env.subst('$PROGNAME')}.bin"]
    cmd = " ".join(
        ['"$PYTHONEXE"', '"$OBJCOPY"', "--chip", env.subst("$BOARD_MCU"), "merge_bin", "-o", f'"{out}"']
        + [f'"{x}"' for x in images]
    )
    env.Execute(cmd)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_bin)  # noqa: F821
