"""Build standalone UAV waypoints from the regional scene's collision geometry."""

from itertools import combinations, product


MINIMUM_SOLO_CORRIDOR_CLEARANCE = 4.75


def crosses_box(a, b, box):
    first, last = 0.0, 1.0
    for start, end, lower, upper in zip(a, b, box[::2], box[1::2]):
        delta = end - start
        if abs(delta) < 1e-9:
            if not lower <= start <= upper:
                return False
            continue
        entry, exit_ = sorted(((lower - start) / delta, (upper - start) / delta))
        first, last = max(first, entry), min(last, exit_)
        if first > last:
            return False
    return True


def regional_waypoints(layout, geometry, flight_defaults):
    flight = dict(flight_defaults)
    cruise = layout.data["flight"]["cruise_altitude"]
    # Reserve room for lidar-based braking near static facades. The shared
    # 2.5 m geometric clearance alone puts the solo route in the egress zone.
    clearance = max(layout.data["flight"]["corridor_clearance"], MINIMUM_SOLO_CORRIDOR_CLEARANCE)
    flight.update(home="logistics_center", cruise_altitude=cruise,
                  safety_margin=clearance,
                  maximum_obstacle_height=max(building["height"] for building in geometry.values()),
                  maximum_delivery_altitude=max(
                      flight["first_floor_altitude"] + (building["floors"] - 1) * flight["floor_height"]
                      for building in geometry.values()))
    waypoints = {}
    for name, (x, y, yaw) in layout.all_stops().items():
        if name != flight["home"] and name not in layout.buildings:
            continue
        waypoints[name] = {"x": x, "y": y, "yaw": yaw,
                           "label": layout.buildings.get(name, layout.hub)["label"]}
        if name in layout.buildings:
            waypoints[name]["maximum_floor"] = geometry[name]["floors"]

    obstacles = []
    for building in geometry.values():
        if building["height"] >= cruise - clearance:
            x0, x1, y0, y1 = building["bounds"]
            obstacles.append((x0 - clearance, x1 + clearance, y0 - clearance, y1 + clearance))

    nodes = dict(waypoints)
    xmin, xmax, ymin, ymax = layout.bounds
    # Corners just outside the padded boxes allow detours at cruise altitude.
    for index, (x0, x1, y0, y1) in enumerate(obstacles):
        for corner, (x, y) in enumerate(product((x0 - .35, x1 + .35), (y0 - .35, y1 + .35))):
            if xmin < x < xmax and ymin < y < ymax and not any(
                    crosses_box((x, y), (x, y), box) for box in obstacles):
                nodes[f"corner_{index}_{corner}"] = {"x": x, "y": y}

    edges = []
    for first, second in combinations(nodes, 2):
        a, b = [(nodes[name]["x"], nodes[name]["y"]) for name in (first, second)]
        if a != b and not any(crosses_box(a, b, obstacle) for obstacle in obstacles):
            edges.append([first, second])
    return {"flight": flight, "waypoints": waypoints, "corridor_nodes": nodes, "corridor_edges": edges}
