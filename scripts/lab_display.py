#!/usr/bin/env python3
"""Refresh private X11 credentials shared with the simulation container."""
import json
import os
from pathlib import Path
import struct
import sys


def desktop_authority(data, display):
    """Retain this display's cookies using FamilyWild for the container hostname."""
    number = display.rsplit(':', 1)[-1].split('.', 1)[0].encode()
    records, offset = [], 0
    while offset < len(data):
        if offset + 2 > len(data):
            raise ValueError('Truncated Xauthority record')
        offset += 2  # Original address family.
        fields = []
        for _ in range(4):
            if offset + 2 > len(data):
                raise ValueError('Truncated Xauthority field')
            length = struct.unpack_from('!H', data, offset)[0]
            offset += 2
            if offset + length > len(data):
                raise ValueError('Truncated Xauthority value')
            fields.append(data[offset:offset+length])
            offset += length
        _, record_number, protocol, cookie = fields
        if record_number in (number, b'') and protocol == b'MIT-MAGIC-COOKIE-1':
            values = (b'', record_number, protocol, cookie)
            records.append(b'\xff\xff' + b''.join(struct.pack('!H', len(v)) + v for v in values))
    if not records:
        raise ValueError('No authorization cookie for the current display')
    return b''.join(dict.fromkeys(records))


def refresh(workspace, environment=None):
    environment = os.environ if environment is None else environment
    display = environment.get('DISPLAY')
    if not display:
        return False
    source = Path(environment.get('XAUTHORITY') or Path.home() / '.Xauthority')
    if not source.is_file():
        return False
    authority = desktop_authority(source.read_bytes(), display)
    directory = Path(workspace) / '.lab-display'
    directory.mkdir(mode=0o700, exist_ok=True)
    def publish(name, contents):
        target = directory / name
        if target.exists() and target.read_bytes() == contents:
            return
        # Replace within the mounted directory, so readers never see a partial cookie.
        temporary = directory / (name + f'.{os.getpid()}.tmp')
        descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(descriptor, 'wb') as output:
            output.write(contents)
        temporary.replace(target)
    publish('Xauthority', authority)
    publish('display.json', json.dumps({'display': display}).encode())
    return True


if __name__ == '__main__':
    try:
        refresh(sys.argv[1])
    except (OSError, ValueError) as error:
        print(f'Desktop credential refresh failed: {error}', file=sys.stderr)
        sys.exit(1)
