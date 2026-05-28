#!/usr/bin/env python3
"""
Read encoder counter value and Measurement 1 (CH0)
from ODOT CT-5112 via CN-8021 coupler.
"""

import canopen, time

# --- CANopen configuration ---
CAN_INTERFACE = "can0"
BITRATE = 250000
NODE_ID = 3  # CN-8021 Node ID

# --- Object dictionary entries ---
INDEX_COUNTER_CH0 = 0x6402
SUB_COUNTER_CH0   = 0x01   # Counter value (CH0)
SUB_MEASURE1_CH0  = 0x03   # Measurement 1 (CH0)

def main():
    net = canopen.Network()
    print(f"Connecting to {CAN_INTERFACE} @ {BITRATE} bps …")
    net.connect(bustype="socketcan", channel=CAN_INTERFACE, bitrate=BITRATE)

    node = canopen.RemoteNode(NODE_ID, None)
    net.add_node(node)
    print(f"Connected to node {NODE_ID}\nPress Ctrl +C to stop.\n")

    try:
        while True:
            # Read 4-byte counter and measurement values
            raw_count = node.sdo.upload(INDEX_COUNTER_CH0, SUB_COUNTER_CH0)

            count = int.from_bytes(raw_count, "little", signed=True)
            # meas1 = int.from_bytes(raw_meas1, "little", signed=True)

            print(f"\rCount CH0 = {count} ", end="", flush=True)
            time.sleep(0.3)

    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        net.disconnect()

if __name__ == "__main__":
    main()
