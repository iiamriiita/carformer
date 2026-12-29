import json
import os
import sys
import carla

sys.path.append(r"C:\Program Files\CARLA_0.9.16\PythonAPI\carla")
from agents.navigation.global_route_planner import GlobalRoutePlanner

client = carla.Client("127.0.0.1", 2000)
client.set_timeout(10.0)
world = client.get_world()
amap = world.get_map()

grp = GlobalRoutePlanner(amap, sampling_resolution=2.0)
spawns = amap.get_spawn_points()

# Encadenamos 9 puntos en Town03 para lograr ~2.2 - 2.5 km de ruta urbana
indices = [0, 18, 36, 54, 72, 90, 108, 25, 0]
route_points = []

for i in range(len(indices) - 1):
    idx_a = indices[i] % len(spawns)
    idx_b = indices[i + 1] % len(spawns)
    segment = grp.trace_route(spawns[idx_a].location, spawns[idx_b].location)
    for wp, _ in segment:
        loc = wp.transform.location
        rot = wp.transform.rotation
        route_points.append({
            "x": round(loc.x, 3),
            "y": round(loc.y, 3),
            "z": round(loc.z, 3),
            "yaw": round(rot.yaw, 3)
        })

start_pt = route_points[0]
end_pt = route_points[-1]

data = {
    "map": amap.name,
    "ego_spawn": {
        "x": start_pt["x"],
        "y": start_pt["y"],
        "z": round(start_pt["z"] + 0.3, 3),
        "yaw": start_pt["yaw"]
    },
    "parking": {
        "x": end_pt["x"],
        "y": end_pt["y"],
        "z": end_pt["z"],
        "yaw": end_pt["yaw"],
        "radius": 5.0
    },
    "route": route_points
}

output_path = r"Z:\Users\laura\Desktop\team-carformers\Scenarios\CUSTOM_BLOCKED\route.json"
os.makedirs(os.path.dirname(output_path), exist_ok=True)
with open(output_path, "w", encoding="utf-8") as f:
    json.dump(data, f, indent=2)

print(f"Ruta guardada: {len(route_points)} puntos (~{len(route_points) * 2} metros).")
print("ego_spawn:", data["ego_spawn"])