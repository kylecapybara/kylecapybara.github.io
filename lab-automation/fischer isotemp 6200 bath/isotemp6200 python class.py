'''
a simple class for serial communications with a Fisher isotemp 6200 heat bath.

author: kyle wodehouse
'''


import os

import serial


class FisherIsotempBath:
    BAUDRATE = 19200
    TIMEOUT_SECONDS = 5
    DETECTION_TIMEOUT_SECONDS = 2

    COMMAND_ENCODING = "ascii"
    RESPONSE_ENCODING = "ascii"
    TERMINATOR = "\r"
    OK_RESPONSE = "OK"
    ERROR_PREFIX = "?"

    READ_TEMPERATURE_COMMAND = "RT"
    READ_EXTERNAL_TEMPERATURE_COMMAND = "RT2"
    READ_DISPLAYED_SETPOINT_COMMAND = "RS"
    SET_DISPLAYED_SETPOINT_COMMAND = "SS"
    READ_SETPOINT_COMMAND = "RS{slot}"
    SET_SETPOINT_COMMAND = "SS{slot}"
    READ_HIGH_TEMPERATURE_FAULT_COMMAND = "RHTF"
    SET_HIGH_TEMPERATURE_FAULT_COMMAND = "SHTF"
    READ_HIGH_TEMPERATURE_WARN_COMMAND = "RHTW"
    SET_HIGH_TEMPERATURE_WARN_COMMAND = "SHTW"
    READ_LOW_TEMPERATURE_FAULT_COMMAND = "RLTF"
    SET_LOW_TEMPERATURE_FAULT_COMMAND = "SLTF"
    READ_LOW_TEMPERATURE_WARN_COMMAND = "RLTW"
    SET_LOW_TEMPERATURE_WARN_COMMAND = "SLTW"
    READ_TEMPERATURE_PRECISION_COMMAND = "RTP"
    SET_TEMPERATURE_RESOLUTION_COMMAND = "STR"
    READ_TEMPERATURE_UNITS_COMMAND = "RTU"
    SET_TEMPERATURE_UNITS_COMMAND = "STU"
    READ_UNIT_ON_COMMAND = "RO"
    SET_UNIT_ON_COMMAND = "SO"
    READ_EXTERNAL_PROBE_COMMAND = "RE"
    SET_EXTERNAL_PROBE_COMMAND = "SE"
    READ_AUTO_RESTART_COMMAND = "RAR"
    SET_AUTO_RESTART_COMMAND = "SAR"
    READ_ENERGY_SAVING_COMMAND = "REN"
    SET_ENERGY_SAVING_COMMAND = "SEN"
    READ_TIME_COMMAND = "RCK"
    READ_DATE_COMMAND = "RDT"
    READ_DATE_FORMAT_COMMAND = "RDF"
    READ_RAMP_STATUS_COMMAND = "RRS"
    SET_PUMP_SPEED_COMMAND = "SPS"
    SET_RAMP_NUMBER_COMMAND = "SRN"
    READ_FIRMWARE_VERSION_COMMAND = "RVER"
    READ_FIRMWARE_CHECKSUM_COMMAND = "RSUM"
    READ_UNIT_FAULT_STATUS_COMMAND = "RUFS"

    def __init__(self, connection):
        self.connection = connection
        self.port = connection.port

    @classmethod
    def open(cls, port, baudrate=None, timeout=None):
        if baudrate is None:
            baudrate = cls.BAUDRATE
        if timeout is None:
            timeout = cls.TIMEOUT_SECONDS

        connection = open_serial_port(
            port,
            baudrate=baudrate,
            timeout=timeout,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
        )
        return cls(connection)

    @classmethod
    def probe(cls, port):
        bath = None
        try:
            bath = cls.open(port, timeout=cls.DETECTION_TIMEOUT_SECONDS)
            bath.read_temperature()
            return bath
        except (OSError, RuntimeError, serial.SerialException, UnicodeDecodeError, ValueError):
            if bath is not None:
                bath.close()

        return None

    def command(self, command):
        self.connection.reset_input_buffer()
        self.connection.write(f"{command}{self.TERMINATOR}".encode(self.COMMAND_ENCODING))
        response = self.connection.readline().decode(self.RESPONSE_ENCODING).strip()
        if response.startswith(self.ERROR_PREFIX):
            raise RuntimeError(f"Isotemp error response: {response}")
        return response

    def set_command(self, command, value):
        response = self.command(f"{command} {value}")
        if response != self.OK_RESPONSE:
            raise RuntimeError(f"Unexpected Isotemp response: {response}")
        return response

    @staticmethod
    def parse_value_units(response):
        parts = response.split(maxsplit=1)
        if not parts:
            raise ValueError("Empty Isotemp response")

        value_text = parts[0]
        units = parts[1] if len(parts) > 1 else ""
        if value_text[-1:].isalpha() and not units:
            return float(value_text[:-1]), value_text[-1]

        return float(value_text), units

    @staticmethod
    def parse_int_list(response):
        return [int(value.strip()) for value in response.split(",")]

    def read_temperature(self):
        value, _units = self.parse_value_units(self.command(self.READ_TEMPERATURE_COMMAND))
        return value

    def read_external_temperature(self):
        value, _units = self.parse_value_units(self.command(self.READ_EXTERNAL_TEMPERATURE_COMMAND))
        return value

    def read_displayed_setpoint(self):
        value, _units = self.parse_value_units(self.command(self.READ_DISPLAYED_SETPOINT_COMMAND))
        return value

    def set_displayed_setpoint(self, temperature):
        return self.set_command(self.SET_DISPLAYED_SETPOINT_COMMAND, temperature)

    def read_setpoint(self, slot):
        value, _units = self.parse_value_units(
            self.command(self.READ_SETPOINT_COMMAND.format(slot=slot))
        )
        return value

    def set_setpoint(self, slot, temperature):
        return self.set_command(self.SET_SETPOINT_COMMAND.format(slot=slot), temperature)

    def read_high_temperature_fault(self):
        value, _units = self.parse_value_units(self.command(self.READ_HIGH_TEMPERATURE_FAULT_COMMAND))
        return value

    def set_high_temperature_fault(self, temperature):
        return self.set_command(self.SET_HIGH_TEMPERATURE_FAULT_COMMAND, temperature)

    def read_high_temperature_warning(self):
        value, _units = self.parse_value_units(self.command(self.READ_HIGH_TEMPERATURE_WARN_COMMAND))
        return value

    def set_high_temperature_warning(self, temperature):
        return self.set_command(self.SET_HIGH_TEMPERATURE_WARN_COMMAND, temperature)

    def read_low_temperature_fault(self):
        value, _units = self.parse_value_units(self.command(self.READ_LOW_TEMPERATURE_FAULT_COMMAND))
        return value

    def set_low_temperature_fault(self, temperature):
        return self.set_command(self.SET_LOW_TEMPERATURE_FAULT_COMMAND, temperature)

    def read_low_temperature_warning(self):
        value, _units = self.parse_value_units(self.command(self.READ_LOW_TEMPERATURE_WARN_COMMAND))
        return value

    def set_low_temperature_warning(self, temperature):
        return self.set_command(self.SET_LOW_TEMPERATURE_WARN_COMMAND, temperature)

    def read_temperature_precision(self):
        return float(self.command(self.READ_TEMPERATURE_PRECISION_COMMAND))

    def set_temperature_resolution(self, resolution):
        return self.set_command(self.SET_TEMPERATURE_RESOLUTION_COMMAND, resolution)

    def read_temperature_units(self):
        return self.command(self.READ_TEMPERATURE_UNITS_COMMAND)

    def set_temperature_units(self, units):
        return self.set_command(self.SET_TEMPERATURE_UNITS_COMMAND, units)

    def read_unit_on(self):
        return self.command(self.READ_UNIT_ON_COMMAND) == "1"

    def set_unit_on(self, enabled):
        return self.set_command(self.SET_UNIT_ON_COMMAND, int(bool(enabled)))

    def read_external_probe_enabled(self):
        return self.command(self.READ_EXTERNAL_PROBE_COMMAND) == "1"

    def set_external_probe_enabled(self, enabled):
        return self.set_command(self.SET_EXTERNAL_PROBE_COMMAND, int(bool(enabled)))

    def read_auto_restart_enabled(self):
        return self.command(self.READ_AUTO_RESTART_COMMAND) == "1"

    def set_auto_restart_enabled(self, enabled):
        return self.set_command(self.SET_AUTO_RESTART_COMMAND, int(bool(enabled)))

    def read_energy_saving_mode(self):
        return self.command(self.READ_ENERGY_SAVING_COMMAND)

    def set_energy_saving_mode(self, mode):
        return self.set_command(self.SET_ENERGY_SAVING_COMMAND, mode)

    def read_time(self):
        return self.command(self.READ_TIME_COMMAND)

    def read_date(self):
        return self.command(self.READ_DATE_COMMAND)

    def read_date_format(self):
        return self.command(self.READ_DATE_FORMAT_COMMAND)

    def read_ramp_status(self):
        return self.command(self.READ_RAMP_STATUS_COMMAND)

    def set_pump_speed(self, speed):
        return self.set_command(self.SET_PUMP_SPEED_COMMAND, speed)

    def set_ramp_number(self, ramp_number):
        return self.set_command(self.SET_RAMP_NUMBER_COMMAND, ramp_number)

    def read_firmware_version(self):
        return self.command(self.READ_FIRMWARE_VERSION_COMMAND)

    def read_firmware_checksum(self):
        return self.command(self.READ_FIRMWARE_CHECKSUM_COMMAND)

    def read_unit_fault_status(self):
        return self.parse_int_list(self.command(self.READ_UNIT_FAULT_STATUS_COMMAND))

    def close(self):
        self.connection.close()


FischerIsotempBath = FisherIsotempBath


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
