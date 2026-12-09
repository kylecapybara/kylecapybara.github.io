import os
import time

import serial


class AccumetMeter:
    BAUDRATE = 9600
    TIMEOUT_SECONDS = 30
    DETECTION_TIMEOUT_SECONDS = 2

    SERIAL_ENCODING = "cp437"
    COMMAND_ENCODING = "ascii"
    EXPECTED_FIELDS = 24
    DATE_FIELD = 5
    TIME_FIELD = 6
    CONDUCTIVITY_FIELD = 8
    TEMPERATURE_FIELD = 12

    PROMPT = "> "
    SYSTEM_COMMAND = "SYSTEM\r"
    SET_CSV_COMMAND = "SETCSV\r"

    def __init__(self, connection):
        self.connection = connection
        self.port = connection.port

    @classmethod
    def open(cls, port, timeout=None):
        if timeout is None:
            timeout = cls.TIMEOUT_SECONDS

        connection = open_serial_port(
            port,
            baudrate=cls.BAUDRATE,
            timeout=timeout,
        )
        return cls(connection)

    @classmethod
    def probe(cls, port):
        meter = None
        try:
            meter = cls.open(port, timeout=cls.DETECTION_TIMEOUT_SECONDS)
            response = meter.command(cls.SYSTEM_COMMAND)
            if "accumet" in response.lower() or "ab330" in response.lower():
                return meter
            meter.close()
        except (OSError, RuntimeError, serial.SerialException, UnicodeDecodeError):
            if meter is not None:
                meter.close()

        return None

    def command(self, command):
        self.connection.reset_input_buffer()
        self.connection.write(command.encode(self.COMMAND_ENCODING))
        return self.read_until_prompt()

    def read_until_prompt(self):
        chunks = []
        deadline = time.monotonic() + self.connection.timeout

        while time.monotonic() < deadline:
            chunk = self.connection.read(1)
            if not chunk:
                continue

            chunks.append(chunk)
            if b"".join(chunks).endswith(self.PROMPT.encode(self.COMMAND_ENCODING)):
                break

        return b"".join(chunks).decode(self.SERIAL_ENCODING, errors="replace")

    def set_csv_output(self):
        self.command(self.SET_CSV_COMMAND)

    def reset_input_buffer(self):
        self.connection.reset_input_buffer()

    def read_measurement(self):
        fields = self.connection.readline().decode(self.SERIAL_ENCODING).split(",")
        if len(fields) != self.EXPECTED_FIELDS:
            return None

        try:
            return {
                "date": fields[self.DATE_FIELD],
                "time": fields[self.TIME_FIELD],
                "conductivity": float(fields[self.CONDUCTIVITY_FIELD]),
                "temperature": float(fields[self.TEMPERATURE_FIELD]),
            }
        except ValueError:
            return None

    def close(self):
        self.connection.close()


def port_is_open(port):
    """Return True if another Linux process already has this device open."""
    if os.name == "nt":
        return False

    target_device = os.path.realpath(port)
    proc_dir = "/proc"

    if not os.path.exists(target_device):
        raise FileNotFoundError(f"Serial port does not exist: {port}")

    if not os.path.isdir(proc_dir):
        return False

    for pid in os.listdir(proc_dir):
        if not pid.isdigit():
            continue

        fd_dir = os.path.join(proc_dir, pid, "fd")
        try:
            for fd in os.listdir(fd_dir):
                fd_path = os.path.join(fd_dir, fd)
                try:
                    if os.path.realpath(fd_path) == target_device:
                        return True
                except OSError:
                    continue
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue

    return False


def open_serial_port(port, **serial_kwargs):
    if port_is_open(port):
        raise RuntimeError(f"Serial port is already open: {port}")

    if os.name != "nt":
        serial_kwargs["exclusive"] = True

    return serial.Serial(port=port, **serial_kwargs)
