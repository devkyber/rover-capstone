"""Astra 24 motion limits, including a complete selector-state restart."""
import re
import subprocess
import sys


def check(executable, kind):
    raw = subprocess.check_output([executable], text=True)
    marker, count = ('cut=', 14) if kind == 'joined' else ('edge=', 4)
    blocks = raw.split(marker)[1:]
    assert len(blocks) == count, raw
    for block in blocks:
        row = dict(re.findall(r'(\w+)=([-0-9.]+)', block))
        assert int(row['contact']) == int(row['reversals']) == 0, block
        assert float(row['idle']) <= 1. and float(row['stopped']) < .05, block
        # Immutable base 265851a results from the same native pixel scenes.
        minimum = .472237 if kind == 'joined' else 1.92
        assert float(row['x']) >= minimum - 1.e-6, block
        if kind == 'door':
            samples = [list(map(float, s.split()[1:])) for s in block.splitlines()
                       if s.startswith('sample ')]
            assert len(samples) == 160
            lateral = [s[4] for s in samples if abs(s[4]) > .01]
            assert not any(a*b < 0 for a, b in zip(lateral, lateral[1:]))
            jerk = sorted(abs(c[4]-2*b[4]+a[4])/.1**2
                          for a, b, c in zip(samples, samples[1:], samples[2:]))
            assert jerk[int(.95*(len(jerk)-1))] <= 1.e-6
    print(f'{kind}: {count} native cases; progress, contacts, idle and oscillation pass')


if __name__ == '__main__':
    check(*sys.argv[1:])
