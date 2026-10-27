"""End-to-end check of the Uno emulator's serial protocol over its pty (no Gazebo, no hardware)."""
import os, select, subprocess, time
import pytest

LINK = '/tmp/uno_test_pty'


@pytest.fixture(scope='module')
def port():
    p = subprocess.Popen(['ros2', 'run', 'uno_nav2_bringup', 'uno_emulator', '--ros-args', '-p', f'link:={LINK}'])
    for _ in range(100):
        if os.path.exists(LINK): break
        time.sleep(0.1)
    fd = os.open(LINK, os.O_RDWR | os.O_NOCTTY)
    yield fd
    os.close(fd); p.terminate(); p.wait(5)


def xfer(fd, seq, l, r):
    os.write(fd, f'V,{seq},{l},{r}\n'.encode()); buf = b''
    end = time.time() + 1.0
    while b'\n' not in buf and time.time() < end:
        if select.select([fd], [], [], 0.1)[0]: buf += os.read(fd, 256)
    f = buf.decode().strip().split(',')
    assert f[0] == 'E' and len(f) == 6 and int(f[1]) == seq
    return int(f[2]), int(f[3]), int(f[4])


def drive(fd, seq0, pwm, secs):
    t = None
    for k in range(int(secs * 50)):
        t = xfer(fd, seq0 + k, pwm, pwm); time.sleep(0.02)
    return t


def test_ticks_are_directionless(port):
    a = xfer(port, 1, 0, 0)
    b = drive(port, 10, 200, 1.0)
    assert b[0] > a[0] + 5 and b[1] > a[1] + 5            # forward: counts go up
    c = drive(port, 200, -200, 1.0)
    assert c[0] > b[0] + 5 and c[1] > b[1] + 5            # reverse: counts STILL go up (no direction channel)


def test_stopped_wheels_do_not_tick(port):
    drive(port, 400, 0, 1.0)
    a = xfer(port, 500, 0, 0); time.sleep(0.5); b = xfer(port, 501, 0, 0)
    assert a[:2] == b[:2]


def test_deadband(port):
    drive(port, 600, 0, 0.5)
    a = xfer(port, 700, 0, 0); b = drive(port, 701, 40, 1.0)   # below the 60-PWM dead-band
    assert a[:2] == b[:2]
