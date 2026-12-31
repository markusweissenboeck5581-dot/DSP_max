# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
"""Execute the RX PIO against Philips I2S edges, including lost BCKs."""
from pathlib import Path


def program(name):
    source = (Path(__file__).resolve().parents[1] / "pio" / (name + ".pio")).read_text()
    ops, labels = [], {}
    for line in source.split("% c-sdk")[0].splitlines():
        op = line.split(";")[0].strip()
        if op.endswith(":"):
            labels[op[:-1]] = len(ops)
        elif op == ".wrap_target":
            labels["wrap"] = len(ops)
        elif op and not op.startswith("."):
            ops.append(op.replace(",", "").split())
    return ops, labels


ops, labels = program("i2s_slave_in")
assert len(ops) + len(program("mclk_out")[0]) + 1 <= 32  # lab_source.h
frames = [(0x81234567, 0x7abc0123), (0x12345600, 0), (0, 0xfeedba00),
          (0xaaaaaaaa, 0x55555555), (0x98765432, 0x87654321)]


def receive(stream, start=0, half=12):
    # 12 cycles per half BCK is the shortest at 307.2 MHz and 192 kHz.
    pc = 0
    r = dict(isr=0, x=0, y=0, null=0)
    words = []
    for i, pair in enumerate(stream):
        for bit in range(start if i == 0 else 0, len(pair)):
            data, ws = pair[bit]
            for bck in (0, 1):
                pins = (data, bck, ws)
                for _ in range(half):
                    op, *args = ops[pc]
                    nxt = pc + 1 if pc + 1 < len(ops) else labels["wrap"]
                    if op == "wait":
                        if pins[int(args[2])] != int(args[0]):
                            break
                    elif op == "set":
                        r[args[0]] = int(args[1])
                    elif op == "mov":
                        r[args[0]] = r[args[1]]
                    elif op == "in":
                        assert args == ["pins", "1"]
                        r["isr"] = ((r["isr"] << 1) | data) & 0xffffffff
                    elif op == "jmp":
                        cond = args[0] if len(args) == 2 else "always"
                        if {"always": True, "pin": ws, "!x": not r["x"], "x--": r["x"]}[cond]:
                            nxt = labels[args[-1]]
                        if cond == "x--":
                            r["x"] = (r["x"] - 1) & 0xffffffff
                    elif op == "push":
                        words.append(r["isr"])
                        r["isr"] = 0
                    else:
                        raise AssertionError(op)
                    pc = nxt
    return words


wire = [[((pair[b // 32] >> (31 - b % 32)) & 1, int(31 <= b < 63))
         for b in range(64)] for pair in frames]
expected = [word for pair in frames[1:] for word in pair]
for start in range(63):
    assert receive(wire, start) == expected, start
for offset in (9, 21, *[k for k in range(1, 32) if k not in (9, 21)]):
    for channel in (0, 32):
        damaged = wire.copy()
        damaged[2] = wire[2][:channel] + wire[2][channel + offset:]
        # A slip in the right slot may require another whole frame to reacquire.
        actual = receive(damaged)
        assert actual in (expected[:2] + expected[4:], expected[:2] + expected[6:]), (offset, channel, actual)
print(f"PASS: I2S RX {len(ops)} instructions, 63 startup phases, 62 bit slips")
