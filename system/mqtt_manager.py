"""
MQTT communication manager.

Responsibilities:
- connect to the configured MQTT broker
- subscribe to the wheelchair command topic
- receive command messages
- publish log messages
- publish file contents (for remote log download)
- report MQTT connection state

This module does NOT interpret commands.
It simply passes received command strings to a callback.

This module assumes Wi-Fi / Internet connectivity already exists.

When imported:
    Nothing happens automatically.

When run directly:
    An MQTT self-test is performed.
"""

import binascii
import json
import ssl
from time import sleep_ms

import machine
from umqtt.simple import MQTTClient  # type: ignore

# ============================================================
# SETTINGS
# ============================================================

# Broker address and credentials live in mqtt.json on the Pico
# (see mqtt.example.json). The repository is public, so they must
# never be committed.
MQTT_CONFIG_FILE = "mqtt.json"
MQTT_DEFAULT_PORT = 8883

MQTT_LOG_TOPIC = b"wheelchair/logs"
MQTT_COMMAND_TOPIC = b"wheelchair/command"
MQTT_FILE_TOPIC = b"wheelchair/file"

MQTT_KEEPALIVE = 60


# ============================================================
# STATE
# ============================================================
mqtt_client = None
command_callback = None
mqtt_connected = False


# ============================================================
# INTERNAL MESSAGE CALLBACK
# ============================================================
def _message_received(topic, message):
    """
    Internal callback used by umqtt.simple.

    Command messages are decoded and passed to the callback
    registered by set_command_callback().
    """
    if topic != MQTT_COMMAND_TOPIC:
        return

    try:
        command = message.decode()
    except Exception:  # noqa: BLE001
        return

    if command_callback is None:
        return

    try:
        command_callback(command)
    except Exception as error:  # noqa: BLE001
        # A bad command handler must not crash MQTT processing.
        print("Command callback error:", error)


# ============================================================
# COMMAND CALLBACK
# ============================================================
def set_command_callback(callback):
    """
    Set the function that receives command strings.

    Example:

        def command_received(command):
            print(command)

        set_command_callback(command_received)

    The callback receives one string argument.
    """
    global command_callback

    command_callback = callback


# ============================================================
# CONFIGURATION
# ============================================================
def load_config():
    """
    Read mqtt.json: {"host": ..., "port": 8883, "user": ..., "password": ...}

    Raises an exception if the file is missing or incomplete.
    """
    with open(MQTT_CONFIG_FILE, "r") as file:
        config = json.load(file)

    for key in ("host", "user", "password"):
        if not config.get(key):
            raise ValueError(f"{MQTT_CONFIG_FILE} has no '{key}'")

    return config


# ============================================================
# CONNECTION
# ============================================================
def connect(log=print):
    """
    Connect to the MQTT broker and subscribe to commands.

    Wi-Fi must already be connected.

    Returns True on success.
    Returns False on failure.
    """
    global mqtt_client
    global mqtt_connected

    mqtt_connected = False
    mqtt_client = None

    try:
        config = load_config()
        client_id = binascii.hexlify(machine.unique_id())
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)

        # This is the TLS configuration already tested
        # successfully with the Pico and HiveMQ.
        context.verify_mode = ssl.CERT_NONE
        client = MQTTClient(
            client_id=client_id,
            server=config["host"],
            port=config.get("port", MQTT_DEFAULT_PORT),
            user=config["user"],
            password=config["password"],
            keepalive=MQTT_KEEPALIVE,
            ssl=context
        )

        client.set_callback(_message_received)

        log("Connecting to MQTT.")

        client.connect()

        log("MQTT connected.")

        client.subscribe(MQTT_COMMAND_TOPIC)

        log(f"Subscribed to {MQTT_COMMAND_TOPIC.decode()}")

        mqtt_client = client
        mqtt_connected = True

        return True
    except Exception as error:  # noqa: BLE001
        mqtt_client = None
        mqtt_connected = False

        log(f"MQTT connection failed: {error}")

        return False


# ============================================================
# DISCONNECT
# ============================================================
def disconnect():
    """
    Disconnect MQTT if possible.

    Safe to call even when MQTT is already disconnected.
    """
    global mqtt_client
    global mqtt_connected

    if mqtt_client is not None:
        try:
            mqtt_client.disconnect()
        except Exception:  # noqa: BLE001, S110
            pass

    mqtt_client = None
    mqtt_connected = False


# ============================================================
# STATUS
# ============================================================
def is_connected():
    """
    Return whether this module currently considers MQTT
    connected.

    A later network error will cause this state to become False.
    """
    return (mqtt_connected and mqtt_client is not None)


# ============================================================
# PUBLISH LOG
# ============================================================
def send_log(message):
    """
    Publish one message to wheelchair/logs.

    Returns True if publishing succeeded.
    Returns False if MQTT is unavailable or publishing fails.

    A network failure is deliberately swallowed.
    """
    global mqtt_client
    global mqtt_connected

    if not is_connected():
        return False

    try:
        mqtt_client.publish( # type: ignore
            MQTT_LOG_TOPIC,
            str(message).encode()
        )

        return True
    except Exception:  # noqa: BLE001
        mqtt_client = None
        mqtt_connected = False

        return False


# ============================================================
# PUBLISH FILE CHUNK
# ============================================================
def send_file_chunk(text):
    """
    Publish one piece of a file to wheelchair/file.

    Returns True on success, False otherwise (as send_log).
    """
    global mqtt_client
    global mqtt_connected

    if not is_connected():
        return False

    try:
        mqtt_client.publish(MQTT_FILE_TOPIC, text.encode())  # type: ignore

        return True
    except Exception:  # noqa: BLE001
        mqtt_client = None
        mqtt_connected = False

        return False


# ============================================================
# RECEIVE / SERVICE MQTT
# ============================================================
def check_messages():
    """
    Check once for incoming MQTT messages.

    This function does NOT wait for a message.

    If a command is waiting, _message_received() will be called.

    Returns True if MQTT remains usable.
    Returns False if MQTT is unavailable or an error occurs.
    """
    global mqtt_client
    global mqtt_connected

    if not is_connected():
        return False

    try:
        mqtt_client.check_msg() # type: ignore

        return True
    except Exception:  # noqa: BLE001
        mqtt_client = None
        mqtt_connected = False

        return False


# ============================================================
# SELF-TEST
# ============================================================
def self_test():
    """
    Test MQTT communication.

    This test assumes Wi-Fi is already available or can be
    established using system.wifi_manager.

    The test:
    - connects to Wi-Fi
    - connects to MQTT
    - subscribes to wheelchair/command
    - sends a test log message
    - waits for incoming commands

    No commands are executed.
    Received messages are only printed.

    Stop the test with Ctrl-C.
    """
    print()
    print("==============================")
    print("MQTT MANAGER SELF-TEST")
    print("==============================")
    print()

    # --------------------------------------------------------
    # WIFI
    # --------------------------------------------------------
    print("1. Connecting to Wi-Fi...")

    try:
        from system import wifi_manager
    except ImportError:
        # This makes direct execution a little more convenient
        # on MicroPython installations where the import context
        # differs.
        import wifi_manager

    if not wifi_manager.is_connected() and not wifi_manager.connect():
        print()
        print("FAILED: Wi-Fi connection failed.")
        return

    print()
    print("OK: Wi-Fi connected.")
    print(f"IP: {wifi_manager.ip_address()}")

    # --------------------------------------------------------
    # RECEIVE CALLBACK
    # --------------------------------------------------------
    print()
    print("2. Installing test command callback.")

    def test_command_received(command):
        print()
        print("------------------------------")
        print("COMMAND RECEIVED")
        print("------------------------------")
        print(command)
        print("------------------------------")
        print()

    set_command_callback(test_command_received)

    # --------------------------------------------------------
    # MQTT CONNECTION
    # --------------------------------------------------------
    print()
    print("3. Connecting to MQTT...")

    if not connect():
        print()
        print("==============================")
        print("MQTT SELF-TEST FAILED")
        print("==============================")
        return

    # --------------------------------------------------------
    # PUBLISH TEST
    # --------------------------------------------------------
    print()
    print("4. Testing MQTT publishing...")

    if send_log("MQTT manager self-test connected."):
        print("OK: Test log published.")
    else:
        print("FAILED: Could not publish test log.")

        disconnect()

        return

    # --------------------------------------------------------
    # RECEIVE TEST
    # --------------------------------------------------------
    print()
    print("5. Testing MQTT reception.")
    print()
    print("Send a command from the Mac, for example:")
    print()
    print("    wheelchair-send hello")
    print()
    print("Waiting for commands.")
    print("Press Ctrl-C to finish the test.")
    print()

    try:
        while True:
            if not check_messages():
                print()
                print("MQTT connection was lost.")
                break

            sleep_ms(50)
    except KeyboardInterrupt:
        print()
        print("Self-test stopped.")

    # --------------------------------------------------------
    # CLEANUP
    # --------------------------------------------------------
    disconnect()

    print("MQTT disconnected.")
    print()
    print("==============================")
    print("MQTT SELF-TEST FINISHED")
    print("==============================")
    print()


# ============================================================
# RUN DIRECTLY
# ============================================================
if __name__ == "__main__":
    self_test()
