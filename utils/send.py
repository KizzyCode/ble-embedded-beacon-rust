# A CircuitPython script to send BLE beacons

import board
import digitalio
import time
import traceback
import _bleio

try:
    if _bleio.adapter is None:
        raise RuntimeError("This CircuitPython board has no usable BLE adapter")

    _bleio.adapter.start_advertising(
        b"\x1F\x21"
        b"\x21\x84\x0B\xCE\x67\x67\xAA\xBA\xA7\x4F\xBF\x92\x50\x9E\x10\x38"
        b"::ble beacon test message",
        connectable=False,
        interval=1.0,
    )

    print("Sending extended beacons...")
    while True:
        time.sleep(1)


except Exception as error:
    exception = "".join(traceback.format_exception(error))
    print(f"Failed to send beacons: {exception}")

    led = digitalio.DigitalInOut(getattr(board, "LED"))
    led.direction = digitalio.Direction.OUTPUT
    while True:
        led.value = not led.value
        time.sleep(0.2)
