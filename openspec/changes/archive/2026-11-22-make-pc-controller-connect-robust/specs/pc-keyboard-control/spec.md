## ADDED Requirements

### Requirement: Connection is not declared until the bot answers

The application SHALL treat a connection as established only after it has read and parsed at least one complete `ack` frame from the port. A successful `os.open()` or `os.write()` SHALL NOT be sufficient evidence of a live link: on a closed RFCOMM channel both succeed, and the channel then drops with `EOF` several seconds later. While waiting for the first frame, the application SHALL keep sending the current command at the heartbeat rate, so the bot keeps receiving when the channel comes up and the watchdog does not see a silent port; this traffic is also required to keep the HC-06 link alive, which drops in about 5.2 s of one-directional traffic. The wait SHALL be bounded by a time window rather than by a small fixed number of short attempts, and that window SHALL be long enough to cover a lazily established RFCOMM link, which was measured to take 5-20 s on this setup. Arrow keys pressed while waiting SHALL accumulate in the held command and SHALL be visible in the panel, so that a long wait does not silently discard user input.

#### Scenario: Opened-but-dead port is not reported as connected

- **WHEN** the port opens and accepts writes but no `ack` frame arrives because the RFCOMM channel has not come up yet
- **THEN** the application continues waiting and keeps probing instead of reporting a live connection or exiting

#### Scenario: Connection reported only after the first frame

- **WHEN** the first complete `ack` frame arrives after several seconds of waiting
- **THEN** the application reports the link as established at that moment and starts the normal dashboard loop

#### Scenario: Channel comes up on a later attempt

- **WHEN** the RFCOMM channel takes 10 s to come up, which exceeds the short retry budget that used to cause an exit
- **THEN** the application stays in the wait loop and connects without the user having to restart it

#### Scenario: Waiting window expires

- **WHEN** no `ack` frame arrives within the whole waiting window
- **THEN** the application reports a readable error naming the port and the checks to perform, and exits after a final stop command

#### Scenario: Arrow keys pressed while waiting are not lost

- **WHEN** the user presses arrow keys during a long connection wait
- **THEN** the held command changes and the panel shows the new value, and the command is sent once the link is established

#### Scenario: Missing device node fails fast

- **WHEN** the port node does not exist or is not accessible (for example `rfcomm bind` was never run)
- **THEN** the application reports the error immediately instead of waiting out the whole connection window, because retrying cannot create the node

## MODIFIED Requirements

### Requirement: Auto-reconnect on lost link

While running, if the connection to the robot is lost (for example a Bluetooth RFCOMM link that drops), the application SHALL automatically reconnect to the same port and resume sending the current command, keeping the current linear and angular components. It SHALL retry within a bounded time window that is long enough to cover a lazily established RFCOMM link (measured 5-20 s on this setup), rather than a small fixed count of short attempts that expires in a couple of seconds. The same reconnect logic and the same window SHALL apply to the initial connection at start-up, so a slow first connection is not fatal. If the window expires, the application SHALL exit per the graceful-shutdown requirement. A link loss SHALL not reset the user's held command.

#### Scenario: Link drop while driving resumes

- **WHEN** the connection drops while a non-zero command is held
- **THEN** the application reconnects and continues sending the same command without the user having to rebuild it from zero

#### Scenario: Unrecoverable link loss exits cleanly

- **WHEN** the reconnection window expires without a live link
- **THEN** the application prints a readable error message and exits with a final stop command

#### Scenario: Slow first connection at start-up is retried

- **WHEN** the application is launched and the channel needs longer than one short attempt to come up
- **THEN** it keeps retrying within the same window instead of exiting on the first failed attempt

### Requirement: Incoming telemetry is drained while running

While connected, the application SHALL continuously read and discard incoming bytes from the serial port (the bot's keepalive acknowledgements). This keeps the terminal input buffer from filling up, which would otherwise stall the RFCOMM flow control and break the channel over time. Incoming acknowledgement lines SHALL additionally be parsed and rendered live in the telemetry dashboard (separate requirement below), so draining and displaying the data happen together. An empty read that follows a `select()` readiness report SHALL be distinguished from an idle port: a small bounded number of consecutive empty reads SHALL be tolerated, because a `VMIN=0` port may legitimately report readiness without data. If the empty reads continue, the application SHALL treat the channel as closed and enter the reconnect flow. It SHALL NOT spin on the descriptor without delay: a loop that repeatedly reads an already-EOF descriptor at full speed is a defect, not a normal idle state.

#### Scenario: Acknowledgements are drained

- **WHEN** the bot sends `ack ...` lines every ~200 ms while the application is connected
- **THEN** the application reads them promptly so the input buffer does not grow without bound

#### Scenario: Acknowledgements are parsed for display

- **WHEN** a complete `ack` line with `mL/mR/oL/oR/iL/iR` fields arrives
- **THEN** the field values are parsed and pushed into the live telemetry dashboard, and the dashboard is redrawn

#### Scenario: Link closure mid-run is detected via read errors

- **WHEN** the channel closes while driving and a read or write on the port raises an I/O error (for example `EIO` on a dropped RFCOMM link)
- **THEN** the application treats it as a link loss and enters the auto-reconnect flow

#### Scenario: Persistent empty reads mean closure

- **WHEN** the descriptor stays readable but every read returns no data, repeatedly
- **THEN** the application treats the channel as closed, leaves the read loop and enters the reconnect flow instead of spinning on the descriptor

#### Scenario: Occasional empty read is not a closure

- **WHEN** a readiness report yields no data once and data arrives on the next read
- **THEN** the application keeps the connection and continues normally
