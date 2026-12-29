"""
world.py — Connect to CARLA and return the active world.

Single concern: open the client session and return a (client, world) pair.
Does NOT spawn anything; that's ego.py's job.

Map-agnostic. Any quadrant can use this.

Large maps (Town11/12/13 from the AdditionalMaps package) need a longer
timeout and a post-load stabilisation sequence. The connect() function
detects these automatically via the LARGE_MAP_NAMES list and mirrors
the pattern used in carla_ros_node.py:
  load_world() → sleep(3) → world.tick() → sleep(1)
"""

import time
import carla


DEFAULT_HOST    = "localhost"   # assumes SSH tunnel; pass host=<server-ip> if on-LAN
DEFAULT_PORT    = 2000
DEFAULT_TIMEOUT = 30.0

# Town11/12/13 (AdditionalMaps package) are large and take longer to load.
# carla_ros_node uses 240 s; we match that here.
LARGE_MAP_TIMEOUT = 240.0
LARGE_MAP_NAMES   = ("Town11", "Town12", "Town13")


def connect(host=DEFAULT_HOST, port=DEFAULT_PORT, timeout=DEFAULT_TIMEOUT,
            expect_map=None, auto_switch=False, switch_timeout=None):
    """
    Connect to a CARLA server and return (client, world).

    expect_map:     optional string. If given and the server's map name
                    doesn't contain it, either warn or auto-switch.

    auto_switch:    if True and the map doesn't match, call
                    client.load_world(expect_map) to switch.

    switch_timeout: override for the load_world call. Defaults to
                    LARGE_MAP_TIMEOUT (240 s) for Town11/12/13,
                    else 180 s.
    """
    # Pick the right switch timeout automatically if not overridden.
    if switch_timeout is None:
        if expect_map and any(lm in expect_map for lm in LARGE_MAP_NAMES):
            switch_timeout = LARGE_MAP_TIMEOUT
        else:
            switch_timeout = 180.0

    print(f"Connecting to CARLA at {host}:{port} (timeout {timeout}s) ...")
    client = carla.Client(host, port)
    client.set_timeout(timeout)
    world    = client.get_world()
    map_name = world.get_map().name
    print(f"Connected. Map: {map_name}")

    if expect_map and expect_map not in map_name:
        if auto_switch:
            print(f"  Server is on '{map_name}'; switching to '{expect_map}'.")
            print(f"  (timeout {switch_timeout:.0f}s — large maps can take up to 4 min)")
            client.set_timeout(switch_timeout)
            world = client.load_world(expect_map)

            # Post-load stabilisation — mirrors carla_ros_node pattern:
            # sleep(3) -> tick() -> sleep(1) lets the server settle before
            # any actor queries or spawns, especially on large maps.
            time.sleep(3.0)
            world.tick()
            time.sleep(1.0)

            client.set_timeout(timeout)
            map_name = world.get_map().name
            print(f"  Switched. Map: {map_name}")
        else:
            print(f"  WARNING: expected map '{expect_map}' but server has '{map_name}'.")
            print(f"  Switch maps with Scenarios/Test/switch_map.py before running this quadrant,")
            print(f"  or call connect(..., auto_switch=True) to switch automatically.")

    return client, world
