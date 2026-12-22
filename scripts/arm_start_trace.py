"""Capture per-motor SDK replies during an ARM attempt."""

from contextlib import contextmanager
from time import monotonic


@contextmanager
def trace_arm_start(bus, joints):
    start = monotonic()
    events = []
    packet = bus.packet_handler
    original_rx, original_sync, original_write = packet.readRx, bus.sync_read, bus.write
    register = None

    def record(label, begin, detail):
        events.append((begin - start, monotonic() - begin, label, detail))

    def read_rx(port, motor_id, length):
        begin = monotonic()
        result = original_rx(port, motor_id, length)
        if result[1] != 0:
            record(f"{register}: waiting for motor {motor_id}", begin, packet.getTxRxResult(result[1]))
        return result

    def sync_read(name, *args, **kwargs):
        nonlocal register
        register = name
        begin = monotonic()
        try:
            result = original_sync(name, *args, **kwargs)
        except Exception as exc:
            record(f"read {name}", begin, str(exc))
            raise
        else:
            record(f"read {name}", begin, result)
            return result
        finally:
            register = None

    def torque_write(name, joint, value, **kwargs):
        if name != "Torque_Enable" or joint not in joints or value not in (0, 1):
            raise RuntimeError("ARM startup forbids writes other than arm torque on/off")
        begin = monotonic()
        label = f"motor {bus.motors[joint].id} torque={value}"
        try:
            original_write(name, joint, value, **kwargs)
        except Exception as exc:
            record(label, begin, str(exc))
            raise
        else:
            record(label, begin, "write acknowledged")

    packet.readRx, bus.sync_read, bus.write = read_rx, sync_read, torque_write
    try:
        yield events
    finally:
        packet.readRx, bus.sync_read, bus.write = original_rx, original_sync, original_write


def print_arm_trace(events):
    for offset, duration, label, detail in events:
        print(f"ARM TRACE +{1000 * offset:.1f} ms {label} "
              f"({1000 * duration:.1f} ms): {detail}", flush=True)
