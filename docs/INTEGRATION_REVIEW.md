# Serial integration review

## Observed in supplied files

### Control-room ESP32 firmware

`firmware/control_room_receiver/control_room_receiver.ino`:
- Opens USB serial at 115200 baud.
- Receives comma-separated LoRa telemetry from the machine node.
- Prints a formatted, human-readable diagnostic dashboard to the serial output.
- The inspected file does not emit a `MACHINE_DATA:` prefix or a JSON telemetry object.

### Python serial bridge

The supplied `serial_bridge.py`:
- Uses 115200 baud by default.
- Defines `MACHINE_DATA_PREFIX = "MACHINE_DATA:"`.
- Its `parse_machine_data` function ignores lines that do not start with that prefix.
- It then parses the remainder as JSON and requires `device`, `sequence`, `state` and `risk` fields.

## Result

These two supplied source snapshots do not directly interoperate as written. The receiver's human-readable text is not accepted by the bridge's JSON-line parser.

The project owner separately confirms that the deployed full system has been tested with hardware and that live telemetry reaches the dashboard. These facts can both be true if the deployed system uses a different receiver firmware revision, a different bridge revision, or an adapter that was not included in the supplied archives.

## Required resolution

Before describing the checked-in source as a reproducible end-to-end setup, identify the exact deployed versions or provide the missing adapter. Then:
1. Capture one actual serial line from the control-room ESP32.
2. Confirm the bridge's expected field names and message framing.
3. Update one side of the interface deliberately (preserving the original in Git history).
4. Test live hardware telemetry and demo mode separately.
5. Record the exact steps and a redacted sample telemetry message in this document.

No firmware or bridge protocol changes are made in this commit.
