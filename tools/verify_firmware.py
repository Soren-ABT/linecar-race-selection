"""Check Intel HEX payloads, ELF load segments and interrupt vectors after a build."""
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TARGETS = (
    ("STM32F103/Objects10/LineCar10", ".axf", 0x08000000, 0x08010000, 0x20000000,
     0x20005000, {1: "Reset_Handler", 23: "EXTI1_IRQHandler", 46: "TIM4_IRQHandler",
                  53: "USART1_IRQHandler"}),
    ("STM32F103/Objects/LineCar", ".axf", 0x08000000, 0x08010000, 0x20000000,
     0x20005000, {1: "Reset_Handler", 23: "EXTI1_IRQHandler", 46: "TIM4_IRQHandler",
                  53: "USART1_IRQHandler", 55: "USART3_IRQHandler"}),
    ("MSPM0G3507/build/LineCarG3507", ".out", 0, 0x20000, 0x20200000, 0x20208000,
     {1: "Reset_Handler", 15: "SysTick_Handler", 17: "GROUP1_IRQHandler", 29: "UART1_IRQHandler"})
)

SPRINT = (
    ("STM32F103/Objects10/Race1000/LineCar10Race1000",) + TARGETS[0][1:],
    ("MSPM0G3507/build/Race1000/LineCarG3507Race1000",) + TARGETS[2][1:]
)


def ihex(path):
    payload, bank, end = {}, 0, False
    for line in path.read_text(encoding="ascii").splitlines():
        if end or not line.startswith(":"):
            raise ValueError("Malformed Intel HEX file: " + str(path))
        record = bytes.fromhex(line[1:])
        size = record[0]
        address = int.from_bytes(record[1:3], "big")
        if len(record) != size + 5 or sum(record) % 256:
            raise ValueError("Bad Intel HEX record length or checksum")
        kind, data = record[3], record[4:-1]
        if kind == 0:
            for offset, byte in enumerate(data):
                at = bank + address + offset
                if payload.setdefault(at, byte) != byte:
                    raise ValueError("Conflicting Intel HEX segments")
        elif kind in (2, 4):
            bank = int.from_bytes(data, "big") << (4 if kind == 2 else 16)
        elif kind == 1:
            end = True
        elif kind not in (3, 5):
            raise ValueError("Unknown Intel HEX record type")
    if not end or not payload:
        raise ValueError("Incomplete Intel HEX image")
    return payload


def elf(path, first, limit):
    data = path.read_bytes()
    if data[:6] != b"\x7fELF\x01\x01":
        raise ValueError("Expected a 32-bit little-endian ELF")
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", data)
    memory, symbols = {}, {}
    for i in range(header[10]):
        kind, offset, _, physical, size, _, _, _ = struct.unpack_from(
            "<8I", data, header[5] + i*header[9])
        if kind == 1 and first <= physical < limit:
            memory.update((physical+j, b) for j, b in enumerate(data[offset:offset+size]))
    sections = [struct.unpack_from("<10I", data, header[6]+i*header[11]) for i in range(header[12])]
    for section in sections:
        if section[1] != 2:
            continue
        table = sections[section[6]]
        names = data[table[4]:table[4]+table[5]]
        for offset in range(section[4], section[4]+section[5], section[9]):
            name, value = struct.unpack_from("<II", data, offset)
            if name:
                symbols[names[name:names.index(b"\x00", name)].decode(errors="replace")] = value
    return memory, symbols


def check(prefix, extension, first, limit, ram, ram_limit, vectors):
    path = ROOT / prefix
    payload = ihex(path.with_suffix(".hex"))
    image, symbols = elf(path.with_suffix(extension), first, limit)
    if min(payload) != first or max(payload) >= limit or payload != image:
        raise ValueError("HEX and ELF flash image differ: " + prefix)

    def word(addr):
        return int.from_bytes(bytes(payload[addr+i] for i in range(4)), "little")

    stack = word(first)
    if not (ram < stack <= ram_limit and stack % 8 == 0):
        raise ValueError("Invalid initial stack pointer")
    for index, symbol in vectors.items():
        address = word(first + index*4)
        if address & 1 == 0 or address & ~1 not in payload or address != symbols[symbol] | 1:
            raise ValueError("Invalid interrupt vector: " + symbol)
    print(prefix, len(payload), "flash bytes verified;", len(vectors), "vectors; SP", hex(stack))


if __name__ == "__main__":
    for target in TARGETS + SPRINT:
        check(*target)
    if (ROOT / "profiles/HallSprint/selection.json").is_file():
        for path, *spec in SPRINT:
            check(path.replace("Race1000", "HallSprint"), *spec)
