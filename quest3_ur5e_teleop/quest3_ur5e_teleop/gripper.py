"""Optional serial gripper control for Quest trigger commands."""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
from typing import Optional, Protocol


class Logger(Protocol):
    """Small subset of the ROS logger used by this module."""

    def info(self, message: str) -> None:
        ...

    def warning(self, message: str) -> None:
        ...

    def error(self, message: str) -> None:
        ...


@dataclass
class GripperConfig:
    """Runtime settings for the optional USB serial gripper."""

    enabled: bool = False
    protocol: str = "robotiq_2f"
    port: str = "/dev/ttyUSB0"
    baudrate: int = 115200
    slave_id: int = 9
    trigger_threshold: float = 0.5
    mode: str = "toggle"
    open_position: int = 0
    close_position: int = 255
    position_min_delta: int = 3
    speed: int = 128
    force: int = 80
    min_interval: float = 0.15
    activate_on_start: bool = True
    open_on_start: bool = False
    serial_open_command: str = ""
    serial_close_command: str = ""
    strict: bool = False


def _clamp_byte(value: int) -> int:
    return min(255, max(0, int(value)))


def _modbus_crc(payload: bytes) -> bytes:
    crc = 0xFFFF
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return bytes((crc & 0xFF, (crc >> 8) & 0xFF))


def _hex_command(text: str) -> bytes:
    cleaned = text.replace(",", " ").strip()
    if not cleaned:
        return b""
    return bytes(int(part, 16) for part in cleaned.split())


def _bytes_hex(payload: bytes) -> str:
    return " ".join(f"{byte:02X}" for byte in payload)


def _check_crc(frame: bytes) -> bool:
    return len(frame) >= 4 and _modbus_crc(frame[:-2]) == frame[-2:]


def trigger_to_position(
    trigger: float,
    trigger_threshold: float,
    open_position: int,
    close_position: int,
) -> int:
    """Map an analog trigger value to an absolute gripper position."""
    threshold = min(0.95, max(0.0, float(trigger_threshold)))
    value = min(1.0, max(0.0, float(trigger)))
    if value <= threshold:
        ratio = 0.0
    else:
        ratio = (value - threshold) / (1.0 - threshold)
    return _clamp_byte(round(open_position + ratio * (close_position - open_position)))


class SerialGripper:
    """Translate open/close states into serial gripper commands."""

    def __init__(self, config: GripperConfig, logger: Logger) -> None:
        self.config = config
        self.logger = logger
        self._serial = None
        self._lock = threading.Lock()
        self._closed: Optional[bool] = None
        self._position: Optional[int] = None
        self._last_command_at = 0.0

    @property
    def enabled(self) -> bool:
        return self.config.enabled

    @property
    def closed(self) -> Optional[bool]:
        return self._closed

    @property
    def position(self) -> Optional[int]:
        return self._position

    def start(self) -> None:
        """Open the serial device and optionally activate the gripper."""
        if not self.config.enabled:
            self.logger.info("Gripper disabled; upper trigger commands are ignored.")
            return
        try:
            import serial  # type: ignore[import-not-found]
        except ImportError as error:
            raise RuntimeError(
                "python3-serial is required when gripper_enabled:=true"
            ) from error

        self._serial = serial.Serial(
            port=self.config.port,
            baudrate=self.config.baudrate,
            timeout=0.2,
            write_timeout=0.2,
        )
        self.logger.info(
            f"Gripper serial opened: {self.config.port} @ {self.config.baudrate}, "
            f"protocol={self.config.protocol}"
        )
        try:
            if self.config.protocol == "robotiq_2f" and self.config.activate_on_start:
                self._robotiq_activate()
            if self.config.open_on_start:
                self.set_closed(False, force=True)
        except Exception as error:
            self.logger.error(f"Gripper startup failed; disabling gripper: {error}")
            self.stop()
            self.config.enabled = False
            if self.config.strict:
                raise

    def stop(self) -> None:
        """Close the serial device if it was opened."""
        with self._lock:
            if self._serial is not None:
                self._serial.close()
                self._serial = None

    def set_closed(self, closed: bool, force: bool = False) -> bool:
        """Command the gripper and return whether a serial command was sent."""
        if not self.config.enabled:
            return False
        now = time.monotonic()
        with self._lock:
            if self._closed == closed and not force:
                return False
            if not force and now - self._last_command_at < self.config.min_interval:
                return False
            if self._serial is None:
                raise RuntimeError("gripper serial port is not open")
            if self.config.protocol == "robotiq_2f":
                position = (
                    self.config.close_position if closed else self.config.open_position
                )
                self._robotiq_move(position)
                self._position = _clamp_byte(position)
            elif self.config.protocol == "serial_hex":
                command = (
                    self.config.serial_close_command
                    if closed
                    else self.config.serial_open_command
                )
                self._write(_hex_command(command))
                self._position = None
            else:
                raise RuntimeError(f"unsupported gripper protocol: {self.config.protocol}")
            self._closed = closed
            self._last_command_at = now
        self.logger.info(f"Gripper {'close' if closed else 'open'} command sent")
        return True

    def set_position(self, position: int, force: bool = False) -> bool:
        """Command an absolute gripper position and return whether it was sent.

        Robotiq 2F uses 0 as fully open and 255 as fully closed. This is the
        preferred path for proportional trigger control because the trigger maps
        to an aperture target instead of toggling a remembered state.
        """
        if not self.config.enabled:
            return False
        target = _clamp_byte(position)
        now = time.monotonic()
        with self._lock:
            if (
                self._position is not None
                and abs(target - self._position) < self.config.position_min_delta
                and not force
            ):
                return False
            if not force and now - self._last_command_at < self.config.min_interval:
                return False
            if self._serial is None:
                raise RuntimeError("gripper serial port is not open")
            if self.config.protocol != "robotiq_2f":
                raise RuntimeError(
                    "proportional gripper control requires protocol=robotiq_2f"
                )
            self._robotiq_move(target)
            self._position = target
            midpoint = (self.config.open_position + self.config.close_position) / 2.0
            self._closed = target >= midpoint
            self._last_command_at = now
        self.logger.info(f"Gripper position command sent: {target}")
        return True

    def _write(self, payload: bytes, response_bytes: int = 8) -> bytes:
        if not payload:
            raise RuntimeError("empty gripper serial command")
        if self._serial is None:
            raise RuntimeError("gripper serial port is not open")
        self._serial.reset_input_buffer()
        self._serial.write(payload)
        self._serial.flush()
        return self._serial.read(response_bytes)

    def _write_checked(self, payload: bytes, response_bytes: int = 8) -> bytes:
        response = self._write(payload, response_bytes)
        if not response:
            raise RuntimeError(
                "no Modbus response from gripper "
                f"(slave_id={self.config.slave_id}, tx={_bytes_hex(payload)})"
            )
        if response[0] != self.config.slave_id:
            raise RuntimeError(
                "unexpected gripper slave id in response: "
                f"rx={_bytes_hex(response)}, expected={self.config.slave_id}"
            )
        if response[1] & 0x80:
            raise RuntimeError(
                f"gripper Modbus exception: rx={_bytes_hex(response)}"
            )
        if not _check_crc(response):
            raise RuntimeError(f"bad gripper Modbus CRC: rx={_bytes_hex(response)}")
        return response

    def _robotiq_frame(self, body: bytes) -> bytes:
        payload = bytes((self.config.slave_id,)) + body
        return payload + _modbus_crc(payload)

    def _robotiq_activate(self) -> None:
        # Clear activation, then activate. This mirrors the common Robotiq 2F
        # Modbus RTU startup sequence over a USB-RS485 adapter.
        clear = self._robotiq_frame(
            bytes.fromhex("10 03 E8 00 03 06 00 00 00 00 00 00")
        )
        activate = self._robotiq_frame(
            bytes.fromhex("10 03 E8 00 03 06 01 00 00 00 00 00")
        )
        self._write_checked(clear)
        time.sleep(0.05)
        self._write_checked(activate)
        time.sleep(0.2)
        self.logger.info("Robotiq 2F gripper activation command sent")

    def _robotiq_move(self, position: int) -> None:
        body = bytes(
            (
                0x10,
                0x03,
                0xE8,
                0x00,
                0x03,
                0x06,
                0x09,
                0x00,
                0x00,
                _clamp_byte(position),
                _clamp_byte(self.config.speed),
                _clamp_byte(self.config.force),
            )
        )
        self._write_checked(self._robotiq_frame(body))
