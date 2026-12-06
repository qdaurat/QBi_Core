"""Which servo instructions may go on the wire while torque is not allowed.

Pure function, no I/O. ProtocolPacketHandler asks it (through RunstopGuard)
before every packet.

Why position writes have to be blocked, not just torque turned off once: on
the STS3215 a goal-position write switches torque back ON. Nothing in this
repo ever enables torque explicitly -- ServoDriver.command() alone does it --
so a single torque-off would be undone by the very next gait tick.

Allowed while stopped:
  PING, READ, SYNC_READ          -- telemetry, scans, the safety monitor
  WRITE / SYNC_WRITE that only puts 0 into Torque_Enable (addr 40)
Everything else is dropped: position, speed, acceleration, EEPROM, REG_WRITE,
ACTION, RESET...
"""

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

TORQUE_ENABLE_ADDR = 40   # table.STS_SMS_SERIES_CONTROL_TABLE["Torque_Enable"]

_READ_ONLY = {INST_PING, INST_READ, INST_SYNC_READ}


def allowed_while_stopped(instruction, params):
    """True if this instruction is harmless with the runstop engaged.

    `params` are the instruction's parameter bytes, as ProtocolPacketHandler
    sends them (no header, id, length or checksum):
      WRITE       [address, data...]
      SYNC_WRITE  [start_address, data_len, (id, data * data_len) * n]
    """
    params = list(params)
    if instruction in _READ_ONLY:
        return True
    if instruction == INST_WRITE:
        return params == [TORQUE_ENABLE_ADDR, 0]
    if instruction == INST_SYNC_WRITE:
        if len(params) < 2:
            return False
        start, data_len = params[0], params[1]
        if start != TORQUE_ENABLE_ADDR or data_len != 1:
            return False
        entries = params[2:]
        if not entries or len(entries) % 2:
            return False
        return all(value == 0 for value in entries[1::2])
    return False


def is_torque_off_write(instruction, params):
    """True for a write that disables torque (used to track 'already off')."""
    return (instruction in (INST_WRITE, INST_SYNC_WRITE)
            and allowed_while_stopped(instruction, params))
