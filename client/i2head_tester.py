"""
i2head_tester.py

Interactive CLI tool for testing i2Head PCA9685 servos via Arduino.
Works with the data-driven firmware (CFG protocol).

Requires a YAML config file to set servo limits on the Arduino.

Usage:
  python3 client/i2head_tester.py                                # default config/i2head.yaml
  python3 client/i2head_tester.py <config.yaml>                  # default /dev/ttyACM0
  python3 client/i2head_tester.py <config.yaml> /dev/ttyACM1     # custom port
  python3 client/i2head_tester.py <config.yaml> /dev/ttyACM0 115200
"""

import sys
import time
from pathlib import Path

import serial
import yaml

DEFAULT_CONFIG = str(Path(__file__).resolve().parent.parent / 'config' / 'i2head.yaml')
DEFAULT_PORT = '/dev/ttyACM0'
DEFAULT_BAUD = 115200


def read_line(ser: serial.Serial) -> str:
    """Read a stripped line from serial with decode error protection."""
    return ser.readline().decode(errors='replace').strip()


def wait_for_home_ok(ser: serial.Serial, max_lines: int = 20) -> bool:
    """Read lines from Arduino until HOME_OK or timeout."""
    for _ in range(max_lines):
        feedback = read_line(ser)
        if not feedback:
            print('Warning: timed out waiting for HOME_OK from Arduino.')
            return False
        print(f'Arduino: {feedback}')
        if feedback == 'HOME_OK':
            return True
    print('Warning: did not receive HOME_OK within expected lines.')
    return False


def load_config(path: str):
    """Load YAML and return list of (name, cfg) sorted by channel."""
    with open(path) as f:
        config = yaml.safe_load(f)
    servos = []
    if isinstance(config, dict) and isinstance(config.get('servos'), dict):
        for name, cfg in config['servos'].items():
            servos.append((name, cfg))
    servos.sort(key=lambda x: x[1].get('channel', 0))
    return servos


def send_cfg(ser: serial.Serial, servos):
    """Send full config to Arduino firmware."""
    for _name, cfg in servos:
        ch = cfg.get('channel', 0)
        pulse_min = cfg.get('pulse_min', 500)
        pulse_max = cfg.get('pulse_max', 2500)
        angle_min = cfg.get('angle_min', 0)
        angle_max = cfg.get('angle_max', 180)
        home = cfg.get('home', 90)
        rev = 1 if cfg.get('reversed', False) else 0
        cmd = f'CFG:{ch}:{pulse_min}:{pulse_max}:{angle_min}:{angle_max}:{home}:{rev}\n'
        ser.write(cmd.encode())
        resp = read_line(ser)
        print(f'  {cmd.strip()} -> {resp}')

    ser.write(b'CFG_DONE\n')
    print(f'  CFG_DONE -> {read_line(ser)}')

    ser.write(b'HOME\n')
    wait_for_home_ok(ser)


def main():
    if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help'):
        print(__doc__)
        sys.exit(0)

    config_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_CONFIG
    port = sys.argv[2] if len(sys.argv) > 2 else DEFAULT_PORT
    baud = int(sys.argv[3]) if len(sys.argv) > 3 else DEFAULT_BAUD

    servos = load_config(config_path)
    print(f'Loaded {len(servos)} servos from {config_path}')

    try:
        ser = serial.Serial(port, baud, timeout=2)
        print(f'Connected to {port} at {baud} baud')
    except serial.SerialException as e:
        print(f'Error: {e}')
        sys.exit(1)

    time.sleep(2)
    wait_for_home_ok(ser)

    send_cfg(ser, servos)
    print(f'Configured {len(servos)} servos\n')

    for name, cfg in servos:
        print(f'{name} : ch {cfg.get("channel")}')

    print('Commands:')
    print('  ch:ang,ch:ang,...  Set servo channels to angles (Arduino clamps/inverts)')
    print('  home               Move all to home')
    print('  sweep              Test all configured channels')
    print('  quit               Exit\n')

    while True:
        try:
            cmd = input('> ').strip()
        except (EOFError, KeyboardInterrupt):
            break

        if not cmd:
            continue

        if cmd == 'quit':
            break

        if cmd == 'home':
            ser.write(b'HOME\n')
            wait_for_home_ok(ser)
            continue

        if cmd == 'sweep':
            print('Sweeping configured channels...')
            for name, cfg in servos:
                ch = cfg.get('channel', 0)
                a_min = cfg.get('angle_min', 0)
                a_max = cfg.get('angle_max', 180)
                print(f'  Sweeping {name} (ch {ch}: {a_min}..{a_max})')
                step = max(1, (a_max - a_min) // 6)
                for ang in range(a_min, a_max + 1, step):
                    ser.write(f'{ch}:{ang}\n'.encode())
                    ser.readline()  # consume OK response to avoid buffer overflow
                    time.sleep(0.05)
                for ang in range(a_max, a_min - 1, -step):
                    ser.write(f'{ch}:{ang}\n'.encode())
                    ser.readline()
                    time.sleep(0.05)
            print('Sweep done')

            ser.write(b'HOME\n')
            wait_for_home_ok(ser)

            continue

        # Parse and send channel:angle pairs (Arduino clamps/inverts)
        pairs = []
        for part in cmd.split(','):
            part = part.strip()
            if ':' not in part:
                continue
            try:
                ch_str, ang_str = part.split(':', 1)
                ch = int(ch_str.strip())
                ang = int(ang_str.strip())
                pairs.append(f'{ch}:{ang}')
            except ValueError:
                print(f'  Invalid: {part}')
                continue

        if pairs:
            line = ','.join(pairs) + '\n'
            ser.write(line.encode())
            feedback = read_line(ser)
            print(feedback)
        else:
            print('  Unknown command')

    ser.close()
    print('Disconnected.')


if __name__ == '__main__':
    main()
