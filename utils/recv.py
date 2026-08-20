# A circuitpython script to scan for BLE beacons

import board
import digitalio
import time
import traceback
import _bleio

try:
    if _bleio.adapter is None:
        raise RuntimeError("This CircuitPython board has no usable BLE adapter")

    print("Scanning for beacons...")
    for beacon in _bleio.adapter.start_scan(minimum_rssi=-127,extended=True, buffer_size=3072, window=0.1, interval=0.1, active=False):
        if not beacon.connectable and not beacon.scan_response:
            print(beacon.address, beacon.advertisement_bytes)


except Exception as error:
    exception = "".join(traceback.format_exception(error))
    print(f"Failed to listen for beacons: {exception}")

    led = digitalio.DigitalInOut(getattr(board, "LED"))
    led.direction = digitalio.Direction.OUTPUT
    while True:
        led.value = not led.value
        time.sleep(0.2)
