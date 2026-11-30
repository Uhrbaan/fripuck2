"""Inbound side of the robot link.

``TransportMixin`` owns the connection handshake and turns the raw bytes that
arrive from the robot into sensor samples. Everything here runs on the
``ConnectionManager`` background threads, never on the caller's thread.
"""

from threading import Condition

from ._generated import commands_generated as commands
from ._generated import sensors_generated as sensors
from .connection_manager import ConnectionManager

class RobotNotificationError(RuntimeError):
    """Raised in strict mode when the robot reports an error (see ``Notification``)."""

    def __init__(self, notification):
        self.notification = notification
        super().__init__(notification.message or "robot reported an error")


class TransportMixin:
    """See module docstring."""

    def connect(self, manager: ConnectionManager):
        """Starts the connection to the robot via a :class:`ConnectionManager`.

        This call returns immediately. The TCP link is established on a background
        thread, and the manager keeps retrying until it succeeds (and again if the
        robot is switched off and comes back later). Poll ``robot.connected`` to
        know when the robot is actually reachable:

        - ``False`` until the first successful connection,
        - ``True`` while the link is up,
        - ``False`` again if the link drops, back to ``True`` once it reconnects.

        One manager can serve several robots; robot packets are routed back to
        the right ``Robot`` instance by IP address.

        Once connected, sensor data is pushed into the history buffers in the
        background. Read the latest value with ``robot.tof.get()``, or the whole
        window with ``values, timestamps = robot.tof.get_all()``.

        :param manager: The :class:`ConnectionManager` to register with. Keep a
            reference to it for the lifetime of the program and call
            ``manager.shutdown()`` when you are done.

        Example::

            cm = ConnectionManager()
            robot = Robot("192.168.2.214")
            robot.connect(cm)
            ...
            cm.shutdown()
        """
        # Register and capture the send function natively
        self._send_tcp = manager.register_ip(
            self.ip, self._receive_packet, on_connect=self._set_connected
        )

    def _set_connected(self, connected: bool):
        """Called by the connection manager when the TCP link goes up or down."""
        self.connected = connected

    def _receive_packet(self, data: bytes):
        """Decodes one packet received from the robot.

        Two packet kinds arrive on this callback and are told apart by their
        FlatBuffer file identifier:

        * **sensor batches** (UDP, from the telemetry task) carry ``SENS``. They are
          plain FlatBuffers: no size prefix, because the SPI header and then the UDP
          datagram boundary already gave the length. The identifier therefore sits
          right after the root offset, i.e. at byte 4.
        * **command batches** (TCP, currently only robot notifications) carry
          ``CMND``.

        In both cases the buffer starts with the root table offset, so no header has
        to be skipped before parsing.

        TODO: unify both on one framing (size-prefixed) once flatc/flatcc agree on
        the offset; right now that costs more than it solves.
        """
        if len(data) < 8:
            return

        try:
            if sensors.SensorBatch.SensorBatchBufferHasIdentifier(data, 0, size_prefixed=False):
                self._parse_sensor_batch(data)
            elif commands.CommandBatch.CommandBatchBufferHasIdentifier(data, 0, size_prefixed=False):
                self._parse_command_batch(data)
            else:
                print(f"Couldn't parse packet ({len(data)} bytes, {data[:8].hex(' ')})")
        except Exception as exc:  # never let one bad packet kill the receive loops
            print(f"Error while parsing a robot packet: {exc}")

    def _parse_sensor_batch(self, data: bytes):
        batch = sensors.SensorBatch.GetRootAsSensorBatch(data, 0)
        base_timestamp = batch.BaseTimestamp()
        self.tof._parse(base_timestamp, batch)
        self.prox._parse(base_timestamp, batch)
        self.imu._parse(base_timestamp, batch)
        self.ground._parse(base_timestamp, batch)
        self.encoders._parse(base_timestamp, batch)
        self.audio._parse(base_timestamp, batch)
        pass 

    def _parse_command_batch(self, data: bytes):
        """Decodes a batch sent by the robot (currently only Notification packets).

        Runs on the connection thread. Notifications are stored on the robot object
        so the user can inspect the last one, and printed unless the robot was asked
        to be quiet about them.
        """        
        if len(data) < 8:
            return
        # Size-prefixed buffer: the root table offset starts after the 4-byte size.
        batch = commands.CommandBatch.GetRootAsCommandBatch(data, 0)

        for i in range(batch.CommandsLength()):
            command = batch.Commands(i)
            print(f"Command type: {command.CommandType()}")
            if command.CommandType() != commands.Instruction.Notification:
                continue
            # Command.Command() returns a generic Table; the concrete type must be
            # built on top of it (the generated object API cannot cast for us).
            table = command.Command()
            notification = commands.Notification()
            notification.Init(table.Bytes, table.Pos)
            self._handle_notification(commands.NotificationT.InitFromObj(notification))

    def _handle_notification(self, notification: "commands.NotificationT"):
        """Applies one Notification packet: stores it and reports it to the user."""
        # The generated object API keeps FlatBuffer strings as bytes.
        if isinstance(notification.message, bytes):
            notification.message = notification.message.decode(errors="replace")
        if isinstance(notification.filename, bytes):
            notification.filename = notification.filename.decode(errors="replace")

        self.last_notification = notification

        # Informational codes: "file saved", "unchanged", "content changed, send it".
        # They are part of the normal protocol, not errors: only shown when verbose.
        informational = (commands.ErrorCode.None_, commands.ErrorCode.Unchanged, commands.ErrorCode.NeedContent)
        if notification.code in informational:
            if self.notification_verbose:
                print(f"[robot] {notification.message or 'ok'}")
        else:
            text = notification.message or "unknown error"
            where = ""
            if notification.filename:
                where = f" ({notification.filename}" + (f", slot {notification.slot}" if notification.slot >= 0 else "") + ")"
            print(f"[robot] error {text}{where}")

        if self.notification_strict and notification.code not in informational:
            raise RobotNotificationError(notification)

        # Wake anyone waiting on a specific answer (upload_file(), repl()).
        with self._notification_condition:
            self._notification_queue.append(notification)
            self._notification_condition.notify_all()

    def wait_notification(self, timeout: float = 5.0, accept=None):
        """Blocks until the robot sends a Notification, or ``timeout`` expires.

        :param timeout: Seconds to wait; ``None`` waits forever.
        :param accept:  Optional iterable of ``ErrorCode`` values to return; other
                        notifications are discarded while waiting.
        :return: The :class:`commands.NotificationT`, or ``None`` on timeout.
        """
        import time as _time

        deadline = None if timeout is None else _time.monotonic() + timeout
        with self._notification_condition:
            while True:
                while self._notification_queue:
                    note = self._notification_queue.pop(0)
                    if accept is None or note.code in accept:
                        return note
                if deadline is not None:
                    remaining = deadline - _time.monotonic()
                    if remaining <= 0:
                        return None
                else:
                    remaining = None
                self._notification_condition.wait(remaining)
