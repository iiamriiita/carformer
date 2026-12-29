import time
import carla
import pygame

# --- CONFIGURACIÓN DE EJES Y BOTONES (Logitech G29 en Linux) ---
AXIS_STEER = 0       # Volante (-1.0 izquierda a +1.0 derecha)
AXIS_THROTTLE = 2    # Pedal derecho: acelerador
AXIS_BRAKE = 3       # Pedal izquierdo: freno
BTN_REVERSE = 4      # G29 left paddle: alternar marcha atrás
BTN_QUIT = 1         # Botón para detener el script

PEDALS_INVERTED_RANGE = True


def normalize_pedal(raw_val: float) -> float:
    """Convierte la lectura del pedal a un rango limpio [0.0, 1.0]."""
    if PEDALS_INVERTED_RANGE:
        val = (1.0 - raw_val) / 2.0
    else:
        val = raw_val
    return max(0.0, min(1.0, val))


def find_or_spawn_audi(world: carla.World) -> carla.Actor:
    """Busca el Audi A2 activo o recorre los spawn points libres hasta crearlo sin colisión."""
    vehicles = world.get_actors().filter("vehicle.*")
    audis = [v for v in vehicles if "audi" in v.type_id.lower()]

    if len(audis) > 0:
        vehicle = sorted(audis, key=lambda v: v.id)[-1]
        print(f"Controlando tu Audi existente: {vehicle.type_id} (ID {vehicle.id})")
        return vehicle

    bp = world.get_blueprint_library().find("vehicle.audi.a2")
    spawn_points = world.get_map().get_spawn_points()

    for idx, sp in enumerate(spawn_points):
        sp.location.z += 0.3
        vehicle = world.try_spawn_actor(bp, sp)
        if vehicle is not None:
            print(f"Audi creado en spawn point {idx}: {vehicle.type_id} (ID {vehicle.id})")
            return vehicle

    raise RuntimeError("No se encontró ningún spawn point libre en el mapa para el Audi.")


def main() -> None:
    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print("ERROR: No se detecta ningún volante/joystick conectado en Linux.")
        return

    wheel = pygame.joystick.Joystick(0)
    wheel.init()
    print(f"Volante conectado: {wheel.get_name()}")
    print(f"Ejes detectados: {wheel.get_numaxes()} | Botones: {wheel.get_numbuttons()}")

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(10.0)
    world = client.get_world()

    vehicle = find_or_spawn_audi(world)
    vehicle.set_autopilot(False)

    control = carla.VehicleControl()
    reverse_gear = False

    print("\nConducción activa en el Audi. Pulsa Ctrl+C en la terminal para detener.")
    try:
        while True:
            for event in pygame.event.get():
                if event.type == pygame.JOYBUTTONDOWN:
                    if event.button == BTN_REVERSE:
                        reverse_gear = not reverse_gear
                        print(f"Marcha atrás: {'ACTIVADA (R)' if reverse_gear else 'DESACTIVADA (D)'}")
                    elif event.button == BTN_QUIT:
                        raise KeyboardInterrupt

            raw_steer = wheel.get_axis(AXIS_STEER)
            steer = 0.0 if abs(raw_steer) < 0.02 else max(-1.0, min(1.0, raw_steer))

            throttle = normalize_pedal(wheel.get_axis(AXIS_THROTTLE))
            brake = normalize_pedal(wheel.get_axis(AXIS_BRAKE))

            control.steer = float(steer)
            control.throttle = float(throttle)
            control.brake = float(brake)
            control.reverse = reverse_gear
            control.hand_brake = False

            vehicle.apply_control(control)
            time.sleep(1.0 / 60.0)

    except KeyboardInterrupt:
        print("\nDeteniendo script de volante...")
    finally:
        if vehicle.is_alive:
            vehicle.apply_control(carla.VehicleControl(brake=1.0))
        pygame.quit()


if __name__ == "__main__":
    main()