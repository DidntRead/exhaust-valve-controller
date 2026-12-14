# PlatformIO pre-build script for the BLE passkey.
#
# main/CMakeLists.txt reads the passkey (EVC_BLE_PASSKEY environment variable, else ble_passkey.txt) when
# CMake configures. PlatformIO re-runs CMake only when CMakeLists.txt or sdkconfig change, so this script
# forces a reconfigure when the passkey changes, checks its format, and warns on every build when none is set.
import hashlib
import os
import re

Import("env")  # noqa: F821 (provided by PlatformIO)

project_dir = env.subst("$PROJECT_DIR")  # noqa: F821
build_dir = env.subst("$BUILD_DIR")  # noqa: F821

value = os.environ.get("EVC_BLE_PASSKEY", "").strip()
source = "EVC_BLE_PASSKEY"
passkey_file = os.path.join(project_dir, "ble_passkey.txt")
if not value and os.path.isfile(passkey_file):
    with open(passkey_file, encoding="utf-8-sig") as f:
        value = f.readline().strip()
    source = "ble_passkey.txt"

if not value:
    print("\n*** WARNING: no BLE passkey set, building with the generic 111111.")
    print("*** Set the EVC_BLE_PASSKEY environment variable or put 6 digits in ble_passkey.txt.\n")
elif not re.fullmatch(r"[0-9]{6}", value):
    print("\n*** ERROR: the BLE passkey from %s must be exactly 6 digits.\n" % source)
    env.Exit(1)  # noqa: F821

stamp = os.path.join(build_dir, "evc_passkey.stamp")
tag = hashlib.sha256(value.encode()).hexdigest()
old = None
if os.path.isfile(stamp):
    with open(stamp) as f:
        old = f.read().strip()
if old != tag:
    cache = os.path.join(build_dir, "CMakeCache.txt")
    if os.path.isfile(cache):
        os.remove(cache)  # PlatformIO then re-runs CMake, which picks up the new passkey
    os.makedirs(build_dir, exist_ok=True)
    with open(stamp, "w") as f:
        f.write(tag)
