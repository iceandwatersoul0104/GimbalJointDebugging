"""Make pyOCD able to connect through a Horco DAP_WL (CMSIS-DAP) probe.

pyOCD's built-in STM32H723 support calls

    assert self.dp.is_reset_asserted()

before it programs anything.  The DAP_WL firmware does not report the nRESET
line state through DAP_GetState, so that assertion fires on every connect and
aborts the whole session before the flash algorithm runs.

This script downgrades that hard assertion to a warning.  It is idempotent:
running it twice is safe, and running it after a pyOCD upgrade (which restores
the original file) re-applies the fix.

Usage:
    python ensure_pyocd_patch.py [--revert]
"""

import os
import shutil
import sys

MARKER = "probe did not report reset asserted"

ORIGINAL = """    def safe_reset_and_halt(self):
        assert self.dp.is_reset_asserted()
"""

PATCHED = """    def safe_reset_and_halt(self):
        # [local patch] Some CMSIS-DAP probes (Horco DAP_WL) cannot report the
        # nRESET line state through DAP_GetState, so a hard assert here aborts
        # every connect/flash attempt before the flash algorithm ever runs.
        if not self.dp.is_reset_asserted():
            LOG.warning("probe did not report reset asserted; continuing anyway")
"""


def target_path():
    try:
        import pyocd
    except ImportError:
        print("FAIL: pyocd is not installed.  pip install pyocd")
        return None
    root = os.path.dirname(os.path.abspath(pyocd.__file__))
    return os.path.join(root, "target", "builtin", "target_STM32H723xx.py")


def main():
    revert = "--revert" in sys.argv
    path = target_path()
    if not path:
        return 1
    if not os.path.isfile(path):
        print("FAIL: %s not found" % path)
        return 1

    with open(path, "r", encoding="utf-8") as f:
        text = f.read()

    patched = MARKER in text

    if revert:
        if not patched:
            print("already original, nothing to revert")
            return 0
        backup = path + ".orig"
        if not os.path.isfile(backup):
            print("FAIL: %s.orig missing, cannot revert" % path)
            return 1
        shutil.copyfile(backup, path)
        print("reverted from %s.orig" % path)
        return 0

    if patched:
        print("already patched, nothing to do")
        print("  %s" % path)
        return 0

    if ORIGINAL not in text:
        print("FAIL: expected source block not found in %s" % path)
        print("      pyOCD layout changed; inspect the file manually.")
        return 1

    backup = path + ".orig"
    if not os.path.isfile(backup):
        shutil.copyfile(path, backup)
        print("backup -> %s.orig" % path)

    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text.replace(ORIGINAL, PATCHED, 1))

    print("patched  %s" % path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
