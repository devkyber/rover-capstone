"""Check native ELF architecture in a built install without executing it."""
import argparse
import json
from pathlib import Path

MACHINES = {'x86_64': 62, 'aarch64': 183}


def elf_machine(header):
    if not header.startswith(b'\x7fELF'):
        return None
    if len(header) < 20 or header[4] != 2 or header[5] not in (1, 2):
        raise ValueError('unsupported/truncated ELF header')
    return int.from_bytes(header[18:20], 'little' if header[5] == 1 else 'big')


def inspect(root, machine):
    expected = MACHINES[machine]
    native, wrong = {}, []
    for path in sorted(Path(root).rglob('*')):
        if path.is_file():
            with path.open('rb') as stream:
                header = stream.read(20)
            value = elf_machine(header)
            if value is not None:
                name = path.relative_to(root).as_posix()
                native[name] = value
                if value != expected:
                    wrong.append(name)
    return {'pass': bool(native) and not wrong, 'machine': machine,
            'expected_elf_machine': expected, 'elf_files': native, 'wrong_architecture': wrong}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('install', type=Path)
    parser.add_argument('--machine', choices=MACHINES, required=True)
    args = parser.parse_args()
    result = inspect(args.install, args.machine)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['pass'] else 1)
