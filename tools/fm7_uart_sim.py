import argparse
import struct
import sys
import threading
import time

try:
    import serial
except ImportError:
    print("pyserial is required: python -m pip install pyserial")
    raise


SOF = 0x7E
T_STATUS = 0x01
T_CMD = 0x10
T_ACK = 0x11
T_CYCLE_META = 0x20
T_CYCLE_STEP = 0x21
T_PROG_DEF = 0x22

C_START = 1
C_STOP = 2
C_PAUSE = 3
C_ADVANCE = 4
C_SELECT_PROG = 5
C_CLEAR_ALARM = 6
C_SET_OUTPUT = 7
C_PING = 8


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(frame_type, payload=b""):
    length = len(payload)
    body = bytes((length, frame_type)) + payload
    crc = crc16_ccitt(body)
    return bytes((SOF,)) + body + bytes((crc >> 8, crc & 0xFF))


class FrameReader:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        frames = []
        self.buffer.extend(data)
        while True:
            sof = self.buffer.find(bytes((SOF,)))
            if sof < 0:
                self.buffer.clear()
                return frames
            if sof:
                del self.buffer[:sof]
            if len(self.buffer) < 5:
                return frames
            length = self.buffer[1]
            if length > 32:
                del self.buffer[0]
                continue
            total = length + 5
            if len(self.buffer) < total:
                return frames
            frame = bytes(self.buffer[:total])
            del self.buffer[:total]
            received_crc = (frame[-2] << 8) | frame[-1]
            calculated_crc = crc16_ccitt(frame[1:-2])
            if received_crc == calculated_crc:
                frames.append((frame[2], frame[3:-2]))
            else:
                print("[RX] CRC error")
        return frames


ALARM_NAMES = [
    "NONE",
    "LEVEL SENSOR",
    "OVER TEMP",
    "TEMP WATCHDOG",
    "FILL WATCHDOG",
    "VFD FAULT",
    "DOOR FAULT",
    "DRAIN FAULT",
    "SERVICE DUE",
]


class Emulator:
    def __init__(self):
        self.state = 0
        self.alarm = 0
        self.program = 1
        self.cycle_type = 0
        self.cycle_idx = 0
        self.cycle_total = 0
        self.step = 0
        self.step_total = 0
        self.cycle_lib = 0
        self.motor_dir = 0
        self.level_cm = 0
        self.temp_f = 72
        self.rpm = 0
        self.rpm_target = 0
        self.step_secs_left = 0
        self.total_secs_left = 0
        self.level_raw = 0
        self.temp_raw = 1638
        self.outputs = 0
        self.inputs = 1
        self.flags = 2
        self.progress_pct = 0

    def status_payload(self):
        values = struct.pack(
            "<BBBBBBBBBBHHHHHHHHBB",
            self.state,
            self.alarm,
            self.program,
            self.cycle_type,
            self.cycle_idx,
            self.cycle_total,
            self.step,
            self.step_total,
            self.cycle_lib,
            self.motor_dir,
            self.level_cm,
            self.temp_f,
            self.rpm,
            self.rpm_target,
            self.step_secs_left,
            self.total_secs_left,
            self.level_raw,
            self.temp_raw,
            self.outputs,
            self.inputs,
            self.flags,
            self.progress_pct,
        )
        return values

    def handle_command(self, payload):
        if len(payload) != 2:
            print("[RX] invalid command frame")
            return
        command, argument = payload
        print(f"[RX] command={command} argument={argument}")
        if command == C_START:
            if self.alarm:
                print("[EMU] start ignored: active alarm")
            else:
                self.state = 1 if self.state != 2 else 1
        elif command == C_STOP:
            self.state = 0
            self.progress_pct = 0
        elif command == C_PAUSE:
            self.state = 2 if self.state == 1 else self.state
        elif command == C_ADVANCE:
            if self.state == 1:
                self.cycle_idx = min(self.cycle_idx + 1, max(1, self.cycle_total))
        elif command == C_SELECT_PROG:
            if self.state == 0:
                self.program = argument
        elif command == C_CLEAR_ALARM:
            self.alarm = 0
            self.state = 0
        elif command == C_SET_OUTPUT:
            output = argument >> 1
            on = argument & 1
            if 0 <= output <= 11:
                if on:
                    self.outputs |= 1 << output
                else:
                    self.outputs &= ~(1 << output)
        elif command == C_PING:
            pass

    def inject_alarm(self, alarm):
        if 1 <= alarm < len(ALARM_NAMES):
            self.alarm = alarm
            self.state = 4
            print(f"[EMU] injected alarm {alarm}: {ALARM_NAMES[alarm]}")

    def print_status(self):
        print(
            f"state={self.state} alarm={ALARM_NAMES[self.alarm] if self.alarm < len(ALARM_NAMES) else self.alarm} "
            f"program={self.program} cycle={self.cycle_idx}/{self.cycle_total} "
            f"step={self.step}/{self.step_total} rpm={self.rpm}/{self.rpm_target} "
            f"level={self.level_cm} temp={self.temp_f} outputs=0x{self.outputs:04X}"
        )


def help_text():
    print(
        "Commands:\n"
        "  status                 print emulator status\n"
        "  start | stop | pause   machine commands\n"
        "  advance                advance cycle\n"
        "  prog <1..30>           select program\n"
        "  alarm <1..8>           inject alarm\n"
        "  clear                  clear alarm\n"
        "  ping                   send ping command\n"
        "  tx <hex>               send raw payload frame: T<type> P<payload hex>\n"
        "  help                   show commands\n"
        "  quit                   exit"
    )


def main():
    parser = argparse.ArgumentParser(description="FM7 UART/STM32 protocol emulator")
    parser.add_argument("--port", required=True, help="Windows COM port, for example COM3")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--interval", type=float, default=0.2)
    args = parser.parse_args()

    emulator = Emulator()
    reader = FrameReader()

    try:
        port = serial.Serial(args.port, args.baud, timeout=0.05)
    except serial.SerialException as exc:
        print(f"Cannot open {args.port}: {exc}")
        return 1

    stop = threading.Event()

    def rx_loop():
        while not stop.is_set():
            data = port.read(256)
            if not data:
                continue
            for frame_type, payload in reader.feed(data):
                if frame_type == T_STATUS:
                    print("[RX] unexpected T_STATUS from controller")
                elif frame_type == T_CMD:
                    emulator.handle_command(payload)
                elif frame_type == T_ACK:
                    if len(payload) == 2:
                        print(f"[RX] ACK command={payload[0]} result={payload[1]}")
                elif frame_type == T_CYCLE_META:
                    print(f"[RX] cycle meta={payload.hex(' ')}")
                elif frame_type == T_CYCLE_STEP:
                    print(f"[RX] cycle step={payload.hex(' ')}")
                elif frame_type == T_PROG_DEF:
                    print(f"[RX] program def={payload.hex(' ')}")
                else:
                    print(f"[RX] unknown type=0x{frame_type:02X} payload={payload.hex(' ')}")

    def tx_loop():
        while not stop.is_set():
            port.write(encode(T_STATUS, emulator.status_payload()))
            stop.wait(args.interval)

    rx_thread = threading.Thread(target=rx_loop, daemon=True)
    tx_thread = threading.Thread(target=tx_loop, daemon=True)
    rx_thread.start()
    tx_thread.start()

    print(f"FM7 UART emulator on {args.port} at {args.baud} baud")
    help_text()

    try:
        while True:
            line = input("> ").strip()
            if not line:
                continue
            parts = line.split()
            command = parts[0].lower()
            if command in ("quit", "exit"):
                break
            if command == "help":
                help_text()
            elif command == "status":
                emulator.print_status()
            elif command == "start":
                port.write(encode(T_CMD, bytes((C_START, 0))))
            elif command == "stop":
                port.write(encode(T_CMD, bytes((C_STOP, 0))))
            elif command == "pause":
                port.write(encode(T_CMD, bytes((C_PAUSE, 0))))
            elif command == "advance":
                port.write(encode(T_CMD, bytes((C_ADVANCE, 0))))
            elif command == "prog" and len(parts) == 2:
                emulator.program = int(parts[1])
                port.write(encode(T_CMD, bytes((C_SELECT_PROG, emulator.program))))
            elif command == "alarm" and len(parts) == 2:
                emulator.inject_alarm(int(parts[1]))
            elif command == "clear":
                port.write(encode(T_CMD, bytes((C_CLEAR_ALARM, 0))))
            elif command == "ping":
                port.write(encode(T_CMD, bytes((C_PING, 0))))
            else:
                print("Unknown command (type help)")
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        port.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
