"""
Small RS232 helper for selected Knauer RID and UV-vis detectors.
The devices continuously stream 5-byte signal/status frames at 12.5 Hz. 
They also accept a small ASCII command set terminated with CR (or CR-LF).

This script is organized to allow for the use of `with`. Here is an example:

```
from knauer_rs232 import KnauerRIDDetector

with KnauerRIDDetector("COM7") as rid:
    frame = rid.read_measurement()
    print(frame.value)
```

The reason you would want this is to prevent leaving ports open.
Similarly, for UV-vis there are convenient methods set up.

```
from knauer_rs232 import KnauerUVVisDetector

with KnauerUVVisDetector("COM7") as uv:
    uv.set_wavelength(254)
    print(uv.read_value())
```

---
NOTE: These devices use a null modem cable! They will not connect with a DB9!
---
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import math
import time
from typing import Optional, Sequence

try:
    import serial
except ImportError:
    serial = None


DEFAULT_BAUDRATE = 9600
DEFAULT_BYTESIZE = 8
DEFAULT_PARITY = "N"
DEFAULT_STOPBITS = 2
DEFAULT_TIMEOUT = 1.0
FRAME_SIZE = 5


@dataclass(frozen=True)
class KnauerFrame:
    """Decoded 5-byte word from a Knauer detector."""
    raw: bytes
    value: float
    scan: bool
    start: bool
    invalid: bool
    positive_ack: bool = False
    negative_ack: bool = False
    wavelength_nm: Optional[int] = None

    @property
    def is_ack(self) -> bool:
        return self.positive_ack or self.negative_ack

    @property
    def is_measurement(self) -> bool:
        return not self.is_ack and self.wavelength_nm is None


class _KnauerRS232Connection:
    """
    Shared RS232 protocol for Knauer detector classes.
    """

    detector_type = "Knauer"

    def __init__(
        self,
        port: str,
        *,
        baudrate: int = DEFAULT_BAUDRATE,
        bytesize: int = DEFAULT_BYTESIZE,
        parity: str = DEFAULT_PARITY,
        stopbits: int = DEFAULT_STOPBITS,
        timeout: float = DEFAULT_TIMEOUT,
        open_immediately: bool = True,
    ) -> None:
        if serial is None:
            raise ImportError(
                "pyserial is required to open a connection! "
            )

        self.port = port
        self.serial = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=bytesize,
            parity=parity,
            stopbits=stopbits,
            timeout=timeout,
        )
        if not open_immediately:
            self.serial.close()

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def open(self) -> None:
        if not self.serial.is_open:
            self.serial.open()

    def close(self) -> None:
        if self.serial.is_open:
            self.serial.close()

    @staticmethod
    def bytes_to_binary_string(data: bytes) -> str:
        return "".join(format(byte, "08b") for byte in data)

    @staticmethod
    def decode_frame(raw: Sequence[int]) -> KnauerFrame:
        """
        Decode one synchronized 5-byte Knauer data word.

        Signal values are returned in the same units as the original RID
        scripts: 1000 * mantissa * 2^(exponent - 23), typically mRIU for RID.
        """
        if len(raw) != FRAME_SIZE:
            raise ValueError(f"Knauer frames must be exactly {FRAME_SIZE} bytes")

        data = bytes(raw)
        scan = bool(data[0] & 0x40)
        start = bool(data[0] & 0x20)
        invalid = bool(data[0] & 0x10)

        positive_ack = scan and start and invalid
        negative_ack = scan and start and not invalid
        wavelength_nm = _KnauerRS232Connection._decode_wavelength(data)

        if positive_ack or negative_ack or wavelength_nm is not None:
            return KnauerFrame(
                raw=data,
                value=0.0,
                scan=scan,
                start=start,
                invalid=invalid,
                positive_ack=positive_ack,
                negative_ack=negative_ack,
                wavelength_nm=wavelength_nm,
            )

        value = 0.0 if invalid else _KnauerRS232Connection._decode_signal_value(data)
        return KnauerFrame(
            raw=data,
            value=value,
            scan=scan,
            start=start,
            invalid=invalid,
        )

    @staticmethod
    def _decode_signal_value(data: bytes) -> float:
        mantissa = data[3] >> 1
        mantissa |= data[2] << 6
        mantissa |= data[1] << 13
        mantissa |= (data[0] & 0x0F) << 20

        if mantissa & 0x00800000:
            mantissa -= 1 << 24

        raw_exp = (data[4] | (data[3] << 7)) & 0xFF
        exponent = raw_exp - 256 if raw_exp >= 0x80 else raw_exp
        return float(1000.0 * math.ldexp(mantissa, exponent - 23))

    @staticmethod
    def _decode_wavelength(data: bytes) -> Optional[int]:
        # PDF section 3: 11110111 01111111 01110xxx 0xxxxxxx 01111111
        if (
            data[0] == 0xF7
            and data[1] == 0x7F
            and (data[2] & 0xF8) == 0x70
            and (data[3] & 0x80) == 0x00
            and data[4] == 0x7F
        ):
            return ((data[2] & 0x07) << 7) | (data[3] & 0x7F)
        return None

    def read_frame(self, *, timeout: Optional[float] = None) -> KnauerFrame:
        """
        Read the next synchronized 5-byte word.

        Synchronization follows the protocol rule that only the first byte has
        bit 7 set. Bytes are consumed until a valid frame shape is found.
        """
        deadline = self._deadline_from_timeout(timeout)

        while True:
            first = self._read_exactly(1, deadline)
            if not first:
                raise TimeoutError("Timed out waiting for the first frame byte")
            if not first[0] & 0x80:
                continue

            rest = self._read_exactly(FRAME_SIZE - 1, deadline)
            if len(rest) != FRAME_SIZE - 1:
                raise TimeoutError("Timed out waiting for a complete frame")

            raw = first + rest
            if all((byte & 0x80) == 0 for byte in raw[1:]):
                return self.decode_frame(raw)

    def read_measurement(
        self,
        *,
        timeout: Optional[float] = None,
        include_invalid: bool = False,
    ) -> KnauerFrame:
        """Read frames until a signal measurement frame is received."""
        deadline = self._deadline_from_timeout(timeout)
        return self._read_next_wanted_measurement(
            deadline=deadline,
            include_invalid=include_invalid,
        )

    def read_value(
        self,
        *,
        timeout: Optional[float] = None,
        include_invalid: bool = False,
    ) -> float:
        """Read one signal measurement and return only its numeric value."""
        frame = self.read_measurement(
            timeout=timeout,
            include_invalid=include_invalid,
        )
        return frame.value

    def read_valid_measurement(self, *, timeout: Optional[float] = None) -> KnauerFrame:
        """Read one valid signal measurement frame."""
        return self.read_measurement(timeout=timeout, include_invalid=False)

    def read_valid_value(self, *, timeout: Optional[float] = None) -> float:
        """Read one valid signal measurement and return only its numeric value."""
        return self.read_valid_measurement(timeout=timeout).value

    def read_latest_measurement(
        self,
        *,
        timeout: Optional[float] = None,
        include_invalid: bool = False,
    ) -> KnauerFrame:
        """
        Clear queued input, then read the next signal measurement.

        This is useful when the detector has been streaming for a while and you
        want a fresh value rather than an older frame already waiting in the
        serial buffer.
        """
        self.clear_input()
        return self.read_measurement(
            timeout=timeout,
            include_invalid=include_invalid,
        )

    def read_latest_value(
        self,
        *,
        timeout: Optional[float] = None,
        include_invalid: bool = False,
    ) -> float:
        """Clear queued input, then read one signal value."""
        return self.read_latest_measurement(
            timeout=timeout,
            include_invalid=include_invalid,
        ).value

    def clear_input(self) -> None:
        """Discard unread bytes already waiting in the serial input buffer."""
        self.serial.reset_input_buffer()

    def clear_output(self) -> None:
        """Discard bytes waiting in the serial output buffer."""
        self.serial.reset_output_buffer()

    def clear_buffers(self) -> None:
        """Discard unread input bytes and unsent output bytes."""
        self.clear_input()
        self.clear_output()

    def _is_wanted_measurement(
        self,
        frame: KnauerFrame,
        *,
        include_invalid: bool,
    ) -> bool:
        if not frame.is_measurement:
            return False
        if frame.invalid and not include_invalid:
            return False
        return True

    def _read_next_wanted_measurement(
        self,
        *,
        deadline: Optional[float],
        include_invalid: bool,
    ) -> KnauerFrame:
        while True:
            frame = self.read_frame(timeout=self._remaining(deadline))
            if self._is_wanted_measurement(frame, include_invalid=include_invalid):
                return frame

    def iter_measurements(self, *, include_invalid: bool = False):
        """Yield measurement frames forever."""
        while True:
            yield self.read_measurement(include_invalid=include_invalid)

    def record_csv(
        self,
        filename: Optional[str] = None,
        *,
        skip: int = 0,
        duration_seconds: Optional[float] = None,
        max_rows: Optional[int] = None,
        max_points: Optional[int] = None,
        include_invalid: bool = False,
    ) -> tuple[str, int]:
        """
        Clear input and record signal values to a CSV file.

        The CSV is written line by line with columns:
            time, signal

        Args:
            filename: Optional CSV filename. If omitted, the detector type and
                start date/time are used.
            skip: Number of received measurement points to skip between saved
                rows. Use 0 to save every point, 1 to save every other point,
                2 to save every third point, and so on.
            duration_seconds: Optional recording duration in seconds.
            max_rows: Optional number of CSV data rows to write.
            max_points: Optional number of received measurement points to read,
                including points skipped by the skip setting.
            include_invalid: If True, invalid/error measurement frames are
                recorded as 0.0 values. If False, they are ignored.

        Returns:
            A tuple of (filename, rows_written).
        """
        if skip < 0:
            raise ValueError("skip must be 0 or greater")
        if duration_seconds is not None and duration_seconds < 0:
            raise ValueError("duration_seconds must be 0 or greater")
        if max_rows is not None and max_rows < 0:
            raise ValueError("max_rows must be 0 or greater")
        if max_points is not None and max_points < 0:
            raise ValueError("max_points must be 0 or greater")
        if duration_seconds is None and max_rows is None and max_points is None:
            raise ValueError(
                "Specify duration_seconds, max_rows, or max_points so recording "
                "knows when to stop."
            )

        filename = filename or self._default_csv_filename()
        rows_written = 0
        points_received = 0
        save_every_nth_point = skip + 1

        self.clear_input()
        start_time = time.monotonic()
        stop_time = (
            None
            if duration_seconds is None
            else start_time + duration_seconds
        )

        with open(filename, "w", newline="") as csv_file:
            csv_file.write("time,signal\n")
            csv_file.flush()

            while True:
                if self._recording_limits_reached(
                    stop_time=stop_time,
                    max_rows=max_rows,
                    rows_written=rows_written,
                    max_points=max_points,
                    points_received=points_received,
                ):
                    return filename, rows_written

                read_timeout = self._seconds_until(stop_time)
                try:
                    frame = self.read_measurement(
                        timeout=read_timeout,
                        include_invalid=include_invalid,
                    )
                except TimeoutError:
                    if stop_time is not None and time.monotonic() >= stop_time:
                        return filename, rows_written
                    raise
                should_save = points_received % save_every_nth_point == 0
                points_received += 1

                if not should_save:
                    continue

                elapsed_seconds = time.monotonic() - start_time
                csv_file.write(f"{elapsed_seconds:.7f},{frame.value:.7f}\n")
                csv_file.flush()
                rows_written += 1

    def command(self, command: str, parameter: Optional[object] = None) -> bool:
        """
        Send a command and return True for positive acknowledgement.

        Raises ValueError for a negative acknowledgement and TimeoutError when
        no acknowledgement arrives before the serial/read timeout.
        """
        response = self.command_frame(command, parameter)
        if response.positive_ack:
            return True
        if response.negative_ack:
            raise ValueError(f"Knauer rejected command {command!r}")
        raise RuntimeError(f"Unexpected command response: {response.raw!r}")

    def command_frame(
        self,
        command: str,
        parameter: Optional[object] = None,
        *,
        timeout: Optional[float] = None,
    ) -> KnauerFrame:
        payload = self._format_command(command, parameter)
        self.serial.write(payload)
        self.serial.flush()
        return self._read_command_response(timeout=timeout)

    def _read_command_response(self, *, timeout: Optional[float]) -> KnauerFrame:
        deadline = None if timeout is None else time.monotonic() + timeout
        while True:
            frame = self.read_frame(timeout=self._remaining(deadline))
            if frame.positive_ack or frame.negative_ack:
                return frame

    def _read_exactly(self, size: int, deadline: Optional[float]) -> bytes:
        # read an exact number of bytes, since the message is split across 5 
        chunks = bytearray()
        while len(chunks) < size:
            if deadline is not None and time.monotonic() >= deadline:
                break
            chunk = self.serial.read(size - len(chunks))
            if not chunk:
                if deadline is None:
                    break
                continue
            chunks.extend(chunk)
        return bytes(chunks)

    @staticmethod
    def _recording_limits_reached(
        *,
        stop_time: Optional[float],
        max_rows: Optional[int],
        rows_written: int,
        max_points: Optional[int],
        points_received: int,
    ) -> bool:
        if stop_time is not None and time.monotonic() >= stop_time:
            return True
        if max_rows is not None and rows_written >= max_rows:
            return True
        if max_points is not None and points_received >= max_points:
            return True
        return False

    @staticmethod
    def _seconds_until(stop_time: Optional[float]) -> Optional[float]:
        if stop_time is None:
            return None
        remaining = stop_time - time.monotonic()
        if remaining <= 0:
            return 0
        return remaining

    @staticmethod
    def _remaining(deadline: Optional[float]) -> Optional[float]:
        if deadline is None:
            return None
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("Timed out waiting for Knauer response")
        return remaining

    @staticmethod
    def _deadline_from_timeout(timeout: Optional[float]) -> Optional[float]:
        if timeout is None:
            return None
        return time.monotonic() + timeout

    @staticmethod
    def _format_command(command: str, parameter: Optional[object] = None) -> bytes:
        text = command.strip().upper()
        if parameter is not None:
            text += str(parameter)
        return text.encode("ascii") + b"\r"

    def _default_csv_filename(self) -> str:
        timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        detector_name = self.detector_type.replace(" ", "-")
        return f"{detector_name}_{timestamp}.csv"


class KnauerRIDDetector(_KnauerRS232Connection):
    """
    RS232 interface for Knauer refractive index detectors.

    Example:
        with KnauerRIDDetector("COM7") as detector:
            frame = detector.read_measurement()
            print(frame.value)
    """

    detector_type = "RID"

    def autozero(self) -> bool:
        return self.command("AZ")

    def flush_valve(self) -> bool:
        return self.command("FLUSH")

    def start_timetable(self) -> bool:
        return self.command("START")


class KnauerUVVisDetector(_KnauerRS232Connection):
    """
    RS232 interface for Knauer UV-vis photometers.

    Example:
        with KnauerUVVisDetector("COM7") as detector:
            detector.set_lamp(True)
            detector.set_wavelength(254)
            frame = detector.read_measurement()
            print(frame.value)
    """

    detector_type = "UV-vis"

    def autozero(self) -> bool:
        return self.command("AZ")

    def start_timetable(self) -> bool:
        return self.command("START")

    def set_lamp(self, on: bool) -> bool:
        return self.command("LAMP", "1" if on else "0")

    def lamp_is_on(self) -> bool:
        try:
            return self.command("LAMP")
        except ValueError:
            return False

    def set_wavelength(self, wavelength_nm: int) -> bool:
        if not 0 <= wavelength_nm <= 999:
            raise ValueError("wavelength_nm must be between 0 and 999")
        return self.command("WL", f"{wavelength_nm:03d}")

    def get_wavelength(self, *, timeout: Optional[float] = None) -> int:
        self.serial.write(self._format_command("WL"))
        self.serial.flush()

        deadline = None if timeout is None else time.monotonic() + timeout
        saw_positive_ack = False
        while True:
            frame = self.read_frame(timeout=self._remaining(deadline))
            if frame.positive_ack:
                saw_positive_ack = True
                continue
            if frame.negative_ack:
                raise ValueError("Knauer rejected wavelength request")
            if frame.wavelength_nm is not None:
                return frame.wavelength_nm
            if saw_positive_ack:
                continue
