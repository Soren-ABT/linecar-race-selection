"""Replay sensor inputs through the actual TI Cortex-M Thumb navigation binary.

Requires Python 3.9+ and unicorn 2.1.4. Counts dynamically executed Thumb
instructions. Peripheral I/O, interrupts, flash wait states and cycle timing
are outside this function-level measurement.
"""
import argparse
import csv
import gzip
import hashlib
import io
import json
import math
import struct
from collections import defaultdict
from pathlib import Path

import unicorn
from unicorn import arm_const as arm
from verify_firmware import elf


def float_bits(value):
    return struct.unpack("<I", struct.pack("<f", float(value)))[0]


class ThumbReplay:
    return_pc = 0x1fff0
    sp = 0x20207d00
    state = 0x20204000
    rpm = 0x20205800
    duty = rpm + 16
    target = duty + 16

    def __init__(self, image):
        memory, self.symbols = elf(image, 0, 0x20000)
        if not memory or max(memory) >= self.return_pc:
            raise ValueError("Expected an MSPM0 flash image below the return stub.")
        self.flash = bytearray(0x20000)
        for address, byte in memory.items():
            self.flash[address] = byte
        self.cpu = unicorn.Uc(unicorn.UC_ARCH_ARM, unicorn.UC_MODE_THUMB | unicorn.UC_MODE_MCLASS)
        self.cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M0)
        self.cpu.mem_map(0, 0x20000)
        self.cpu.mem_write(0, bytes(self.flash))
        self.cpu.mem_map(0x20200000, 0x8000)
        self.count = 0
        self.lengths = {}
        self.cpu.hook_add(unicorn.UC_HOOK_BLOCK, self.count_block)

    def count_block(self, cpu, address, size, unused):
        key = (address, size)
        length = self.lengths.get(key)
        if length is None:
            pos = address
            length = 0
            while pos < address + size:
                first = struct.unpack_from("<H", self.flash, pos)[0]
                pos += 4 if (first >> 11) >= 0x1d else 2
                length += 1
            if pos != address + size:
                raise ValueError("Invalid Thumb instruction boundary")
            self.lengths[key] = length
        self.count += length

    def call(self, symbol, words):
        registers = (arm.UC_ARM_REG_R0, arm.UC_ARM_REG_R1, arm.UC_ARM_REG_R2, arm.UC_ARM_REG_R3)
        for reg, word in zip(registers, words):
            self.cpu.reg_write(reg, word & 0xffffffff)
        self.cpu.reg_write(arm.UC_ARM_REG_SP, self.sp)
        self.cpu.reg_write(arm.UC_ARM_REG_LR, self.return_pc | 1)
        if len(words) > 4:
            self.cpu.mem_write(self.sp, struct.pack("<"+"I"*(len(words)-4), *words[4:]))
        self.count = 0
        self.cpu.emu_start(self.symbols[symbol] | 1, self.return_pc, count=1200000)
        if self.cpu.reg_read(arm.UC_ARM_REG_PC) != self.return_pc:
            raise RuntimeError("Target function did not return: "+symbol)
        return self.count

    def step(self, row, pace):
        rpm = [float(row[s+"_rpm"]) for s in ("left", "right")]
        duty = [int(row["previous_"+s+"_pwm"]) for s in ("left", "right")]
        self.cpu.mem_write(self.rpm, struct.pack("<2f", *rpm))
        self.cpu.mem_write(self.duty, struct.pack("<2H", *duty))
        count = self.call("HRace_Step", (self.state, self.rpm, self.duty, int(row["visible"]),
                          float_bits(row["line_position"]), int(row["gyro_used"]),
                          float_bits(row["yaw_dps"]), pace, self.target))
        return count, struct.unpack("<2f", self.cpu.mem_read(self.target, 8))


def profile(args):
    replay = ThumbReplay(args.image)
    individual = []
    nav_pointers = []
    def on_init(cpu, address, size, unused):
        individual.append(1)
        if address == replay.symbols["HNav_Start"] & ~1:
            nav_pointers.append(cpu.reg_read(arm.UC_ARM_REG_R0))
    hook = replay.cpu.hook_add(unicorn.UC_HOOK_CODE, on_init)
    counted = replay.call("HRace_StartTask", (replay.state, args.task))
    replay.cpu.hook_del(hook)
    if counted != len(individual):
        raise ValueError("Block count differed from independent instruction hooks at initialisation")
    if args.odometry:
        if len(nav_pointers) != 1 or not replay.state <= nav_pointers[0] < replay.rpm:
            raise ValueError("Could not locate navigation state in this image")
        replay.call("HNav_ValidPrior", args.odometry)
        if replay.cpu.reg_read(arm.UC_ARM_REG_R0) == 0:
            raise ValueError("Firmware rejected the odometry prior")
        replay.call("HNav_UsePrior", [nav_pointers[0]] + args.odometry)
    stage_names = ("blind", "paint", "stopping", "finished", "lost")
    sampled = defaultdict(list)
    raw = args.trace.read_bytes()
    content = gzip.decompress(raw) if raw.startswith(b"\x1f\x8b") else raw
    ticks = list(csv.DictReader(io.StringIO(content.decode("ascii"))))
    previous = [0.0, 0.0]
    errors = []
    for i, row in enumerate(ticks[:args.ticks] if args.ticks else ticks):
        stage = int(row["stage"])
        if i and int(ticks[i-1]["stage"]) >= 3:
            break
        count, targets = replay.step(row, args.pace)
        if i == 0:
            if not all(0 < v < 20 for v in targets):
                raise ValueError("Unexpected start target, check image, task and target ABI.")
        for wheel, side in enumerate(("left", "right")):
            target = targets[wheel]
            if not math.isfinite(target):
                raise ValueError("Nonfinite target at tick "+str(i))
            previous[wheel] = 0.0 if target <= 0 else max(previous[wheel]-12, min(previous[wheel]+12, target))
            errors.append(abs(previous[wheel]-float(row[side+"_target_rpm"])))
        sampled[stage_names[stage]].append((count, i))
    summary = {}
    for stage, values in sampled.items():
        nums = sorted(n for n, _ in values)
        worst, tick = max(values)
        summary[stage] = dict(ticks=len(nums), median=nums[len(nums)//2],
                              p95=nums[math.ceil(.95*len(nums))-1], maximum=worst, worst_tick=tick)
    return dict(image_sha256=hashlib.sha256(args.image.read_bytes()).hexdigest(),
                trace_uncompressed_sha256=hashlib.sha256(content).hexdigest(), task=args.task, pace=args.pace,
                emulator=unicorn.__version__, instruction_set="Thumb ARMv6-M, Cortex-M0 emulation",
                initialization_dual_count=counted, odometry_prior=args.odometry,
                ticks=sum(len(v) for v in sampled.values()),
                maximum_target_difference_rpm=max(errors), stage_by_input_trace=summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", required=True, type=Path)
    parser.add_argument("--trace", required=True, type=Path, help="Recorded H-course sensor inputs")
    parser.add_argument("--odometry", nargs=3, type=int, metavar=("D", "W", "B"),
                        help="Use the same distance, turn and bias settings as the trace")
    parser.add_argument("--task", type=int, choices=range(1, 5), default=4)
    parser.add_argument("--pace", type=int, choices=range(40, 101), default=100)
    parser.add_argument("--ticks", type=int, default=0, help="0 replays the full trace")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.ticks < 0:
        parser.error("--ticks must be nonnegative")
    data = json.dumps(profile(args), indent=2, allow_nan=False)+"\n"
    if args.output:
        args.output.write_text(data, encoding="utf-8")
    print(data, end="")
