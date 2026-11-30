"""
Wi-Fi manager.

Responsibilities:
- load known Wi-Fi networks from wifi.json
- save Wi-Fi networks to wifi.json
- add, update or remove a saved Wi-Fi network
- connect to a known Wi-Fi network that is in range
- report current Wi-Fi status

This module knows nothing about MQTT, commands, LEDs,
wheelchair control, or software updates.

When imported:
    Nothing happens automatically.

When run directly:
    A non-destructive Wi-Fi self-test is performed.
"""

import json
from time import sleep_ms, ticks_diff, ticks_ms

import network

# ============================================================
# SETTINGS
# ============================================================
WIFI_FILE = "wifi.json"

# Maximum time spent trying each configured network.
WIFI_TIMEOUT_MS = 10000


# ============================================================
# STATE
# ============================================================
wlan = None


# ============================================================
# CONFIGURATION
# ============================================================
def load_networks():
    """
    Load the list of configured Wi-Fi networks.

    Returns an empty list if the file cannot be read or its
    contents are invalid.
    """
    try:
        with open(WIFI_FILE, "r") as file:
            config = json.load(file)
    except Exception:  # noqa: BLE001
        return []

    networks = config.get("networks", [])

    if not isinstance(networks, list):
        return []

    return networks


def save_networks(networks):
    """
    Save the supplied network list to wifi.json.

    Returns True on success.
    Returns False on failure.
    """
    if not isinstance(networks, list):
        return False

    try:
        config = {"networks": networks}

        with open(WIFI_FILE, "w") as file:
            json.dump(config, file)

        return True
    except Exception:  # noqa: BLE001
        return False


def add_network(ssid, password):
    """
    Add a Wi-Fi network to wifi.json.

    If the SSID already exists, its password is replaced.

    Returns True if successfully saved.
    Returns False otherwise.

    This function only stores the credentials.
    It does NOT change the current Wi-Fi connection.
    """
    if not ssid:
        return False

    networks = load_networks()
    found = False

    for entry in networks:
        if not isinstance(entry, dict):
            continue

        if entry.get("ssid") == ssid:
            entry["password"] = password
            found = True

            break

    if not found:
        networks.append({"ssid": ssid, "password": password})

    return save_networks(networks)


def remove_network(ssid):
    """
    Remove a saved Wi-Fi network.

    Returns True if it was found and the file saved.
    """
    networks = load_networks()
    kept = [
        entry for entry in networks
        if not (isinstance(entry, dict) and entry.get("ssid") == ssid)
    ]

    if len(kept) == len(networks):
        return False

    return save_networks(kept)


def saved_ssids():
    """Return the saved SSIDs in file order. Passwords are never returned."""
    return [
        entry.get("ssid") for entry in load_networks()
        if isinstance(entry, dict) and entry.get("ssid")
    ]


# ============================================================
# CONNECTION
# ============================================================
def scan_visible(log=print):
    """
    Return {ssid: strongest RSSI in dBm} for the networks in range.

    Returns None if the scan failed or found nothing at all, which
    on the CYW43 can also mean the chip was not ready yet.
    """
    try:
        results = wlan.scan()  # type: ignore
    except Exception as error:  # noqa: BLE001
        log(f"Wi-Fi scan failed: {error}")
        return None

    visible = {}

    for result in results:
        try:
            ssid = result[0].decode()
        except Exception:  # noqa: BLE001
            continue

        rssi = result[3]

        if ssid and (ssid not in visible or rssi > visible[ssid]):
            visible[ssid] = rssi

    if not visible:
        log("Wi-Fi scan found no networks.")
        return None

    return visible


def choose_candidates(networks, visible):
    """
    Saved networks worth trying, best first.

    With a scan result: only networks in range, strongest signal
    first. Without one: all saved networks in file order (the old
    behaviour), so a failed scan never prevents connecting.
    """
    candidates = [
        entry for entry in networks
        if isinstance(entry, dict) and entry.get("ssid")
    ]

    if visible is None:
        return candidates

    candidates = [entry for entry in candidates if entry["ssid"] in visible]
    candidates.sort(key=lambda entry: visible[entry["ssid"]], reverse=True)

    return candidates
def connect(log=print):
    """
    Try each configured Wi-Fi network.

    Returns True if connected.
    Returns False if no configured network can be reached.
    """
    global wlan

    log("Loading Wi-Fi configuration.")

    networks = load_networks()

    if not networks:
        log("No usable Wi-Fi networks configured.")

        return False

    log(f"Found {len(networks)} configured Wi-Fi network(s).")

    # Use the current MicroPython station-interface API.
    wlan = network.WLAN(network.WLAN.IF_STA)

    wlan.active(True)

    # Give the CYW43 Wi-Fi subsystem time to initialise.
    sleep_ms(500)

    # Something may already have connected Wi-Fi.
    if wlan.isconnected():
        log("Wi-Fi already connected.")
        log(f"IP address: {wlan.ifconfig()[0]}")

        return True

    # Scan before connecting.
    #
    # Only saved networks that are actually in range are tried,
    # strongest first. Previously every saved network was tried in
    # turn with a 10 s timeout each, so many saved networks meant
    # a long wait.
    #
    # On the Pico 2 W the scan also gives the CYW43 Wi-Fi
    # subsystem an opportunity to finish initialising before
    # wlan.connect() is called.
    log("Scanning for Wi-Fi networks.")

    visible = scan_visible(log)
    candidates = choose_candidates(networks, visible)

    if visible is not None:
        log(f"{len(candidates)} saved network(s) in range.")

    for entry in candidates:
        ssid = entry["ssid"]
        password = entry.get("password", "")

        if visible is not None:
            log(f"Trying Wi-Fi: {ssid} ({visible[ssid]} dBm)")
        else:
            log(f"Trying Wi-Fi: {ssid}")

        # Disconnect from any previous failed attempt.
        try:
            wlan.disconnect()
        except Exception:  # noqa: BLE001, S110
            pass

        sleep_ms(200)

        try:
            wlan.connect(ssid, password)
        except Exception as error:  # noqa: BLE001
            log(f"Could not start Wi-Fi connection to {ssid}: {error}")

            continue

        start = ticks_ms()

        while not wlan.isconnected():
            if ticks_diff(ticks_ms(), start) >= WIFI_TIMEOUT_MS:
                log(f"Wi-Fi timed out: {ssid}")

                break

            sleep_ms(100)

        if wlan.isconnected():
            log(f"Connected to Wi-Fi: {ssid}")
            log(f"IP address: {wlan.ifconfig()[0]}")

            return True

    log("Could not connect to any configured Wi-Fi network.")

    return False


def disconnect():
    """Disconnect and switch the Wi-Fi radio off."""
    if wlan is None:
        return

    wlan.disconnect()
    wlan.active(False)


# ============================================================
# STATUS
# ============================================================
def is_connected():
    """
    Return True if Wi-Fi is currently connected.
    """
    if wlan is None:
        return False

    try:
        return wlan.isconnected()
    except Exception:  # noqa: BLE001
        return False


def ip_address():
    """
    Return the current IP address.

    Returns None when Wi-Fi is not connected.
    """
    if not is_connected():
        return None

    try:
        return wlan.ifconfig()[0] # type: ignore
    except Exception:  # noqa: BLE001
        return None


def current_ssid():
    """
    Return the SSID of the currently connected network.

    Returns None if unavailable.
    """
    if not is_connected():
        return None

    try:
        return wlan.config("ssid") # type: ignore
    except Exception:  # noqa: BLE001
        return None


# ============================================================
# SELF-TEST
# ============================================================
def self_test():
    """
    Perform a non-destructive test of this module.

    The test:
    - reads wifi.json
    - displays configured SSIDs
    - does NOT display passwords
    - attempts to connect
    - displays the resulting Wi-Fi status

    No Wi-Fi credentials are modified.
    """
    print()
    print("==============================")
    print("WIFI MANAGER SELF-TEST")
    print("==============================")
    print()

    # --------------------------------------------------------
    # CONFIGURATION TEST
    # --------------------------------------------------------
    print("1. Reading wifi.json...")

    networks = load_networks()

    if not networks:
        print("FAILED: No usable networks found.")
        print()
        return

    print(f"OK: Found {len(networks)} configured network(s).")

    for index, entry in enumerate(networks):
        if not isinstance(entry, dict):
            continue

        ssid = entry.get("ssid", "<missing SSID>")

        print(f"   {index + 1}: {ssid}")

    print()

    # --------------------------------------------------------
    # CONNECTION TEST
    # --------------------------------------------------------
    print("2. Testing Wi-Fi connection...")
    print()

    success = connect(log=print)

    print()

    if not success:
        print("FAILED: Could not connect to Wi-Fi.")
        print()
        return

    print("OK: Wi-Fi connected.")

    # --------------------------------------------------------
    # STATUS FUNCTIONS
    # --------------------------------------------------------
    print()
    print("3. Testing status functions...")
    print(f"   is_connected(): {is_connected()}")
    print(f"   current_ssid(): {current_ssid()}")
    print(f"   ip_address(): {ip_address()}")
    print()

    # --------------------------------------------------------
    # RESULT
    # --------------------------------------------------------
    if (is_connected() and ip_address() is not None):
        print("==============================")
        print("WIFI SELF-TEST PASSED")
        print("==============================")
    else:
        print("==============================")
        print("WIFI SELF-TEST FAILED")
        print("==============================")

    print()


# ============================================================
# RUN DIRECTLY
# ============================================================
if __name__ == "__main__":
    self_test()
