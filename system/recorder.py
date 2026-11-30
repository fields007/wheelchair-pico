"""
Flight recorder.

Keeps a rolling record of the chair's state on flash so that a
failure can be analysed afterwards.

FILES
-----
boot.txt
    Boot counter. Incremented on every start.

data0.csv ... dataN.csv
    Ring buffer of CSV rows written by chair_logic, plus lines
    starting with "#" for events (boots, network, commands).
    When the current file reaches DATA_FILE_BYTES, the next file
    in the ring is overwritten. Every file starts with the
    column header, so each one can be opened on its own.

data.idx
    Number of the file currently being written.

The number of ring files is chosen at boot from the free flash
space (at most DATA_FILES_MAX), always leaving FLASH_RESERVE_BYTES
free for updates and the event log.

RULE
----
The recorder must never stop the chair. Every public function
catches its own errors. After a write error the recorder
disables itself and remembers the reason in `error`.

When imported:
    Nothing happens automatically.
"""

import os
from time import ticks_diff, ticks_ms

# ============================================================
# SETTINGS
# ============================================================
BOOT_FILE = "boot.txt"
INDEX_FILE = "data.idx"
DATA_PREFIX = "data"
DATA_SUFFIX = ".csv"

DATA_FILE_BYTES = 128 * 1024
DATA_FILES_MAX = 16
DATA_FILES_MIN = 2
FLASH_RESERVE_BYTES = 256 * 1024

# Unflushed rows are lost on a power cut, so flush often.
FLUSH_INTERVAL_MS = 1000


# ============================================================
# STATE
# ============================================================
boot_number = 0
data_files = 0
enabled = False
error = None

_file = None
_index = 0
_bytes = 0
_header = ""
_last_flush_ms = 0


# ============================================================
# FILE HELPERS
# ============================================================
def data_file_name(index):
    return f"{DATA_PREFIX}{index}{DATA_SUFFIX}"


def _file_size(name):
    try:
        return os.stat(name)[6]
    except OSError:
        return None


def _read_int(name):
    try:
        with open(name, "r") as file:
            return int(file.read().strip())
    except Exception:  # noqa: BLE001
        return None


def _write_int(name, value):
    with open(name, "w") as file:
        file.write(str(value))


def free_bytes():
    """Free space on the internal filesystem in bytes."""
    stat = os.statvfs("/")
    return stat[0] * stat[3]


def _choose_data_files():
    """
    Number of ring files that fit in the flash.

    Space already used by our own data files counts as available,
    because those files will be overwritten anyway.
    """
    own = 0
    for index in range(DATA_FILES_MAX):
        size = _file_size(data_file_name(index))
        if size is not None:
            own += size
    available = free_bytes() + own - FLASH_RESERVE_BYTES
    files = available // DATA_FILE_BYTES
    return max(DATA_FILES_MIN, min(DATA_FILES_MAX, files))


# ============================================================
# START / STOP
# ============================================================
def start():
    """
    Count this boot and open the current ring file for appending.

    Returns the boot number (0 if the counter could not be read).
    """
    global boot_number, data_files, enabled, error

    try:
        boot_number = (_read_int(BOOT_FILE) or 0) + 1
        _write_int(BOOT_FILE, boot_number)

        data_files = _choose_data_files()

        # Remove ring files that no longer fit.
        for index in range(data_files, DATA_FILES_MAX):
            try:
                os.remove(data_file_name(index))
            except OSError:
                pass

        index = (_read_int(INDEX_FILE) or 0) % data_files
        size = _file_size(data_file_name(index))
        if size is not None and size >= DATA_FILE_BYTES:
            index = (index + 1) % data_files
        _open(index, append=True)

        enabled = True
        error = None
    except Exception as exc:  # noqa: BLE001
        enabled = False
        error = f"start: {exc}"

    return boot_number


def _open(index, append):
    """Open ring file `index`. A new or truncated file gets the header."""
    global _file, _bytes, _index, _last_flush_ms

    _close_file()

    name = data_file_name(index)
    size = _file_size(name) if append else None

    if size is not None:
        _file = open(name, "a")
        _bytes = size
    else:
        _file = open(name, "w")
        _bytes = 0
        if _header:
            _write_raw(_header)

    _index = index
    _write_int(INDEX_FILE, index)
    _last_flush_ms = ticks_ms()


def _close_file():
    global _file

    if _file is not None:
        try:
            _file.close()
        except Exception:  # noqa: BLE001, S110
            pass
    _file = None


def close():
    """Flush and close. Call before a deliberate reset."""
    global enabled

    _close_file()
    enabled = False


def _fail(where, exc):
    global enabled, error

    enabled = False
    error = f"{where}: {exc}"
    _close_file()


# ============================================================
# WRITING
# ============================================================
def _write_raw(line):
    global _bytes

    _file.write(line)  # type: ignore
    _file.write("\n")  # type: ignore
    _bytes += len(line) + 1


def set_header(header):
    """
    Set the CSV column header.

    It is written now (once per boot, so a column change between
    software versions is visible in the file) and at the top of
    every new ring file.
    """
    global _header

    _header = header or ""

    if not enabled or not _header:
        return

    try:
        _write_raw(_header)
    except Exception as exc:  # noqa: BLE001
        _fail("header", exc)


def write(line):
    """Append one CSV row, rotating and flushing as needed."""
    global _last_flush_ms

    if not enabled:
        return

    try:
        if _bytes >= DATA_FILE_BYTES:
            _open((_index + 1) % data_files, append=False)

        _write_raw(line)

        now = ticks_ms()
        if ticks_diff(now, _last_flush_ms) >= FLUSH_INTERVAL_MS:
            _file.flush()  # type: ignore
            _last_flush_ms = now
    except Exception as exc:  # noqa: BLE001
        _fail("write", exc)


def note(message):
    """Write an event line (prefixed with '#') into the data timeline."""
    write(f"# {ticks_ms()} {message}")


def flush():
    if not enabled:
        return

    try:
        _file.flush()  # type: ignore
    except Exception as exc:  # noqa: BLE001
        _fail("flush", exc)


# ============================================================
# STATUS
# ============================================================
def current_file():
    return data_file_name(_index) if enabled else None


def describe():
    """One-line summary for the status command."""
    if not enabled:
        return f"Recorder: OFF ({error})"

    return (
        f"Recorder: ON, writing {current_file()} "
        f"({_bytes // 1024} of {DATA_FILE_BYTES // 1024} kB), "
        f"{data_files} ring files"
    )
