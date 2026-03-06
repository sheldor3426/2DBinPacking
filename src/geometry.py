import numpy as np
from shapely.geometry import Polygon, LineString, Point
from shapely.ops import unary_union

class GeometryEngine:
    def __init__(self, parsed_data):
        self.boundary_coords = parsed_data['boundary']
        self.room_poly = Polygon(self.boundary_coords)
        self.door_coords = parsed_data['door']
        self.door_width = parsed_data['door_width']
        self.is_open_inward = parsed_data['is_open_inward']
        self.door_obstacle = self._generate_door_obstacle()
        self.door_center_coords = np.mean(self.door_coords, axis=0)
        self.door_center = Point(self.door_center_coords)

    def _generate_door_obstacle(self):
        if len(self.door_coords) != 2: return None
        p1, p2 = np.array(self.door_coords[0]), np.array(self.door_coords[1])
        line = LineString([p1, p2])
        if not self.is_open_inward: return line.buffer(50.0)
        vec = p2 - p1
        n = np.array([-vec[1], vec[0]])
        if np.linalg.norm(n) == 0: return line.buffer(50.0)
        n_u = n / np.linalg.norm(n)
        mid = (p1 + p2) / 2
        if not self.room_poly.contains(Point(mid + n_u * 1.0)): n_u = -n_u
        p3, p4 = p2 + n_u * self.door_width, p1 + n_u * self.door_width
        return Polygon([p1, p2, p3, p4])

    def is_valid_placement(self, body_poly, clear_poly, placed_polys, placed_clearances, nav_buf=280.0):
        if not body_poly.within(self.room_poly.buffer(0.1)): return False
        if self.door_obstacle and body_poly.intersects(self.door_obstacle): return False
        for ex in placed_polys:
            if body_poly.intersection(ex).area > 1.0: return False
        for ex_clr in placed_clearances:
            if body_poly.intersection(ex_clr).area > 1.0: return False
        if clear_poly:
            if not clear_poly.within(self.room_poly.buffer(-0.1)): return False
            for ex in placed_polys:
                if clear_poly.intersection(ex).area > 1.0: return False
        if nav_buf > 0:
            all_obs = placed_polys + [body_poly]
            if self.door_obstacle: all_obs.append(self.door_obstacle)
            obs_union = unary_union(all_obs).buffer(0.1).buffer(-0.1)
            free_space = self.room_poly.difference(obs_union)
            walkable = free_space.buffer(-nav_buf)
            if walkable.is_empty: return False
            if walkable.geom_type in ['MultiPolygon', 'GeometryCollection']:
                areas = [p.area for p in getattr(walkable, 'geoms', []) if p.geom_type == 'Polygon']
                if len(areas) > 1:
                    areas.sort(reverse=True)
                    if areas[1] > 300_000: return False
        return True