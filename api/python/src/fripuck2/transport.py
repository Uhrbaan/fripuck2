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
        self._manager = manager  # for link statistics, see throughput()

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

        # The same batch can be delivered more than once: the device broadcasts
        # on its /24 (a host receives it twice when several interfaces sit on
        # that network, e.g. Wi-Fi plus a bridge) and multicast duplicates are
        # possible too. A batch carries a fixed set of samples with their own
        # timestamps, so its identity is (base timestamp, sample count, audio).
        # Dropping the repeat keeps the receive rate honest: without this, ToF
        # and proximity looked like they ran at double their real rate.
        identity = (base_timestamp, batch.TofLength(), batch.ProximityLength(),
                    batch.ImuLength(), batch.GroundLength(), batch.EncoderLength(),
                    batch.AudioMetadataLength())
        if data == self._last_sensor_datagram or identity == self._last_sensor_identity:
            self._duplicate_batches += 1
            return
        self._last_sensor_datagram = data
        self._last_sensor_identity = identity

        self.tof._parse(base_timestamp, batch)
        self.prox._parse(base_timestamp, batch)
        self.imu._parse(base_timestamp, batch)
        self.ground._parse(base_timestamp, batch)
        self.encoders._parse(base_timestamp, batch)
        self.audio._parse(base_timestamp, batch)

    def _parse_command_batch(self, data: bytes):
        """Decodes a batch sent by the robot.

        Runs on the connection thread. Two kinds of commands arrive this way:

        * ``Notification``: the result of a command (file upload, script error);
          stored on the robot and printed unless asked to be quiet.
        * ``ConsoleLine``: one line of Lua VM output (``print`` or a runtime error);
          handed to the registered console callbacks in arrival order.

        Ignoring an unknown command type keeps the host compatible with a robot
        running a newer firmware than itself.
        """
        if len(data) < 8:
            return
        batch = commands.CommandBatch.GetRootAsCommandBatch(data, 0)

        for i in range(batch.CommandsLength()):
            command = batch.Commands(i)
            if command.CommandType() == commands.Instruction.Notification:
                # Command.Command() returns a generic Table; the concrete type must
                # be built on top of it (the generated object API cannot cast).
                table = command.Command()
                notification = commands.Notification()
                notification.Init(table.Bytes, table.Pos)
                self._handle_notification(commands.NotificationT.InitFromObj(notification))
            elif command.CommandType() == commands.Instruction.ConsoleLine:
                table = command.Command()
                console_line = commands.ConsoleLine()
                console_line.Init(table.Bytes, table.Pos)
                self._handle_console_line(
                    console_line.Stream(), console_line.Line()
                )

    def _handle_console_line(self, stream: int, line):
        """Applies one line of Lua VM output: stores it and calls the console hooks."""
        if isinstance(line, (bytes, bytearray)):
            line = line.decode(errors="replace")
        if line is None:
            return

        is_error = stream == commands.Stream.Stderr

        with self._console_condition:
            self.console_lines.append((stream, line))
            # Errors are the interesting part: when the buffer wraps, keep the last
            # lines as a terminal scrollback would.
            if len(self.console_lines) > self.console_size:
                del self.console_lines[: len(self.console_lines) - self.console_size]
            self._console_condition.notify_all()

        for callback in list(self._console_listeners):
            try:
                callback(stream, line)
            except Exception as exc:  # a user callback must not kill the receive thread
                print(f"[robot] console callback failed: {exc}")

        # print() and stderr are different things: an error must stand out, which is
        # the only reason this is not a plain pass-through to stdout.
        if self.lua_logs:
            if is_error:
                print(f"[lua error] {line}")
            else:
                print(line)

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

    # ------------------------------------------------------------------ console

    def throughput(self):
        """Returns what the robot link has carried since :meth:`reset_throughput`.

        Measures the bytes that actually arrived (UDP sensor batches and TCP
        notifications/Lua output), so it reflects the wire load of the modules
        currently enabled::

            robot.reset_throughput()
            time.sleep(3)
            stats = robot.throughput()
            print(stats["total"]["kbit_s"], "kbit/s")

        The dictionary is described in :meth:`ConnectionManager.get_stats`.
        Returns ``None`` when the robot was never connected (statistics live in
        the connection manager).
        """
        manager = getattr(self, "_manager", None)
        return manager.get_stats() if manager is not None else None

    def reset_throughput(self):
        """Starts a new throughput measurement window (see :meth:`throughput`)."""
        manager = getattr(self, "_manager", None)
        if manager is not None:
            manager.reset_stats()

    # Lua output state. `lua_logs` is held in a plain attribute with its plain
    # bool name, because user code is likely to read `robot.lua_logs`; `log_lua`
    # stays free for the method. `Robot(log_lua=...)` connects the two for anyone
    # who guesses the method's name instead of the attribute's.
    log_lua = property(
        lambda self: self.lua_logs,
        lambda self, value: setattr(self, "lua_logs", bool(value)),
        doc="Whether Lua VM output is printed on stdout; see :meth:`set_lua_logs`.",
    )

    def set_lua_logs(self, enabled: bool = True):
        """Turns printing of the Lua VM's output on stdout on or off.

        Everything a script prints, and every runtime error it raises, arrives on
        the host anyway; this only decides whether it is also shown on your
        terminal. Printing is **on by default** (:class:`Robot` is created with
        ``lua_logs=True``), so a script behaves like it would locally; turn it off
        for a script that prints in a loop, or when you handle the lines yourself
        with :meth:`on_console`.

        The lines keep accumulating in :meth:`console` and reach registered
        callbacks regardless, so nothing is lost::

            robot.set_lua_logs(False)   # silence print() output
            ...
            robot.set_lua_logs(True)    # show it again

            robot.lua_logs = False      # the same, as an attribute

        :param enabled: ``True`` (default) to print, ``False`` to stay quiet.
        :return: ``self``, so calls can be chained.
        """
        self.lua_logs = bool(enabled)
        return self

    def on_console(self, callback=None):
        """Registers a callback for every line the Lua VM writes.

        The robot redirects its Lua output to the host: ``print(...)`` in a script
        or hook, and runtime errors (``init.lua:42: attempt to index a nil value``),
        arrive as lines. If you only want to see them, do nothing: they are
        printed on stdout by default (see :meth:`log_lua`). Register a callback to
        process them yourself, e.g. to log them somewhere else.

        The callback is called on the connection thread, once per line,
        ``callback(stream, line)`` where ``stream`` is
        :attr:`~fripuck2._generated.commands_generated.Stream.Stdout` or
        ``Stream.Stderr`` and ``line`` is the text without its trailing newline.
        It must not block: append to a list or a ``queue.Queue`` and process the
        data on your own thread.

        A callback runs *in addition to* the default printing; set
        ``robot.lua_logs = False`` first if you want only your callback's output.

        Use it as a decorator or as a plain call::

            @robot.on_console
            def show(stream, line):
                print("ROBOT:", line)

            robot.on_console(lambda stream, line: log(line))

        Call it without an argument to remove every callback::

            robot.on_console()

        :return: The callback, so it can be used as a decorator.
        """
        if callback is None:
            self._console_listeners.clear()
            return None
        self._console_listeners.append(callback)
        return callback

    def console(self, last: int = 20):
        """Returns the last lines written by the Lua VM, oldest first.

        Kept by the robot object as a scrollback, so a script that already ran
        can be inspected after the fact::

            for line in robot.console():
                print(line)

        :param last: Maximum number of lines to return (the whole buffer when it
            is shorter). Pass ``None`` for everything kept.
        :return: A list of strings, as the terminal would have shown them.
        """
        with self._console_condition:
            lines = list(self.console_lines)
        if last is not None:
            lines = lines[-last:]
        return lines

    def wait_console(self, timeout: float = 5.0, contains=None):
        """Blocks until a console line arrives (optionally containing some text).

        Useful when a command's effect is only visible through ``print``, or to
        synchronise with a script's start-up output::

            robot.upload_file(..., slot=1)
            line = robot.wait_console(2.0, contains="ready")

        :param timeout: Seconds to wait; ``None`` waits forever.
        :param contains: Only return a line whose text contains this substring;
            other lines are skipped while waiting.
        :return: The matching line as a string, or ``None`` on timeout.

        Every line received so far is considered, including the ones that arrived
        before the call, so a "ready" printed at boot is not missed.
        """
        import time as _time

        deadline = None if timeout is None else _time.monotonic() + timeout
        seen = 0
        with self._console_condition:
            while True:
                lines = self.console_lines[seen:]
                for _stream, line in lines:
                    if contains is None or contains in line:
                        return line
                seen = len(self.console_lines)
                if deadline is not None:
                    remaining = deadline - _time.monotonic()
                    if remaining <= 0:
                        return None
                else:
                    remaining = None
                self._console_condition.wait(remaining)
