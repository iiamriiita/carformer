"""
switch_map.py — Switch the CARLA server to a different map.

Calls client.load_world() through the SSH tunnel (or LAN-direct). The named map
must already be installed on the server: Town01–07 + Town10HD_Opt come with the
base CARLA install; Town11/12/13 ship in the AdditionalMaps package.

Use this *before* running map_flycam.py when you want to inspect a different map.

Usage:
    python switch_map.py Town07
    python switch_map.py Town04
    python switch_map.py Town10HD_Opt
    python switch_map.py Town07 --host <server-ip>    # LAN-direct (no tunnel)
"""

import argparse

import carla


def main():
    p = argparse.ArgumentParser()
    p.add_argument("map_name", help="e.g. Town07, Town10HD_Opt, Town11")
    p.add_argument("--host", default="localhost",
                   help="CARLA RPC host (default: localhost — assumes SSH tunnel)")
    p.add_argument("--port", type=int, default=2000)
    p.add_argument("--timeout", type=float, default=180.0,
                   help="seconds to wait for the switch (default: 180)")
    args = p.parse_args()

    print(f"Connecting to {args.host}:{args.port} ...")
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)

    current = client.get_world().get_map().name
    print(f"Current map: {current}")

    if args.map_name in current:
        print(f"Already on {args.map_name}, nothing to do.")
        return

    print(f"Switching to {args.map_name} (typically 30-90 seconds) ...")
    client.load_world(args.map_name)
    print(f"Now on: {client.get_world().get_map().name}")


if __name__ == "__main__":
    main()
