"""Relay one local PX4 SITL MAVLink link to QGroundControl on the WSL NAT host."""

import ipaddress
import selectors
import socket
import subprocess


def windows_gateway():
    route = subprocess.check_output(
        ["ip", "-4", "route", "show", "default", "dev", "eth0"], text=True
    ).split()
    if "via" not in route:
        raise ValueError("No WSL NAT gateway on eth0. Use Windows relay with WSL NAT.")
    return str(ipaddress.IPv4Address(route[route.index("via") + 1]))


def relay(local, remote, sitl_endpoint):
    with selectors.DefaultSelector() as poll:
        poll.register(local, selectors.EVENT_READ)
        poll.register(remote, selectors.EVENT_READ)
        while True:
            for event, _ in poll.select():
                try:
                    if event.fileobj is local:
                        packet, sender = local.recvfrom(65535)
                        if sender == sitl_endpoint:
                            remote.send(packet)
                    else:
                        local.sendto(remote.recv(65535), sitl_endpoint)
                except ConnectionRefusedError:
                    # The Windows application may not have opened its UDP port yet.
                    continue


def main():
    host = windows_gateway()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as local, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as remote:
        local.bind(("127.0.0.1", 14550))
        remote.connect((host, 14550))
        print(f"QGC relay: local PX4 127.0.0.1:18570 <-> Windows {host}:14550", flush=True)
        relay(local, remote, ("127.0.0.1", 18570))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
