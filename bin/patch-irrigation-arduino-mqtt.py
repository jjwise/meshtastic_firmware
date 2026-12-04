#!/usr/bin/env python3
# trunk-ignore-all(ruff/F821)
# trunk-ignore-all(flake8/F821): SCons injects Import and env.
"""Avoid a duplicate PUBACK when the callback consumes the entire PUBLISH."""
from pathlib import Path

EMPTY_PUBLISH = """          if (_rxLength == 0) {
            // no payload to read, ack zero length message
"""
PATCHED = EMPTY_PUBLISH.replace(
    "if (_rxLength == 0)", "if (_rxLength == 0 && _rxState == MQTT_CLIENT_RX_STATE_READ_PUBLISH_PAYLOAD)"
)


def patch_mqtt_client(source_path: Path) -> None:
    source = source_path.read_text(encoding="utf-8")
    if source.count(PATCHED) == 1:
        return
    if source.count(EMPTY_PUBLISH) != 1:
        raise RuntimeError("Review the Irrigation MQTT PUBACK patch for this ArduinoMqttClient version")
    source_path.write_text(source.replace(EMPTY_PUBLISH, PATCHED, 1), encoding="utf-8")


if "Import" in globals():
    Import("env")
    source_path = Path(env.subst("$PROJECT_LIBDEPS_DIR/$PIOENV/ArduinoMqttClient/src/MqttClient.cpp"))
    patch_mqtt_client(source_path)
