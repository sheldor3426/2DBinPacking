import math
import numpy as np
from shapely.affinity import rotate, translate
from shapely.geometry import Polygon, Point, LineString
from shapely.ops import unary_union


class LayoutOptimizer:
    def __init__(self, geometry_engine, items_dict):
        self.engine = geometry_engine
        self.fridges = {k: v for k, v in items_dict.items() if 'fridge' in k.lower()}
        self.ice_makers = {k: v for k, v in items_dict.items() if 'ice' in k.lower()}
        self.shelves = {k: v for k, v in items_dict.items() if 'shelf' in k.lower() and 'overshelf' not in k.lower()}
        self.over_shelves = {k: v for k, v in items_dict.items() if 'overshelf' in k.lower()}

        self.items = {}
        for k, v in sorted(self.fridges.items(), key=lambda x: x[1][0] * x[1][1], reverse=True): self.items[k] = v
        for k, v in sorted(self.ice_makers.items(), key=lambda x: x[1][0] * x[1][1], reverse=True): self.items[k] = v
        for k, v in sorted(self.shelves.items(), key=lambda x: x[1][0] * x[1][1], reverse=True): self.items[k] = v
        for k, v in sorted(self.over_shelves.items(), key=lambda x: x[1][0] * x[1][1], reverse=True): self.items[k] = v

        self.placed_items = {}
        self.placed_polys = []
        self.placed_clearances = []
        self.placed_shelves = []
        self.placed_items_info = []
        self.gap = 5.0

    def create_polys_vector(self, center, u, n, span, depth, clr_dist, is_fridge):
        p1 = center - u * (span / 2) - n * (depth / 2)
        p2 = center + u * (span / 2) - n * (depth / 2)
        p3 = center + u * (span / 2) + n * (depth / 2)
        p4 = center - u * (span / 2) + n * (depth / 2)
        body = Polygon([p1, p2, p3, p4])
        clear_p = None
        if is_fridge and clr_dist > 0:
            cp1, cp2 = p4, p3
            cp3, cp4 = p3 + n * clr_dist, p4 + n * clr_dist
            clear_p = Polygon([cp1, cp2, cp3, cp4])
        return body, clear_p

    def get_rails(self, allow_virtual=False):
        rails = []
        coords = self.engine.boundary_coords
        all_lines = []
        for i in range(len(coords) - 1):
            p1, p2 = np.array(coords[i]), np.array(coords[i + 1])
            vec = p2 - p1
            l = np.linalg.norm(vec)
            if l < 10: continue
            u, n = vec / l, np.array([-(vec / l)[1], (vec / l)[0]])
            if not self.engine.room_poly.contains(Point((p1 + p2) / 2 + n * 1.0)): n = -n
            all_lines.append({'id': i, 'p1': p1, 'p2': p2, 'u': u, 'n': n, 'len': l, 'type': 'wall'})

        rails = [line.copy() for line in all_lines]
        for i in range(len(all_lines)):
            line, prev = all_lines[i], all_lines[(i - 1) % len(all_lines)]
            if abs(np.dot(prev['n'], line['n'])) < 0.5:
                proj = np.dot(prev['p2'] - line['p1'], line['n'])
                if proj > 20.0:
                    rails.append({'id': 100 + i, 'p1': line['p1'] + line['n'] * proj, 'u': line['u'], 'n': line['n'],
                                  'len': line['len'], 'type': 'alignment_flush_rail'})
        if allow_virtual:
            for idx, info in enumerate(self.placed_items_info):
                if 'shelf' in info['name'].lower() and 'overshelf' not in info['name'].lower():
                    rails.append({'id': 200 + idx,
                                  'p1': (info['center'] + info['n'] * (info['depth'] / 2)) - info['u'] * (
                                              info['span'] / 2),
                                  'u': info['u'], 'n': info['n'], 'len': info['span'], 'type': 'virtual_shelf_front'})
        return rails, all_lines

    def solve(self):
        print("启动引擎")
        for name, size in self.items.items():
            is_overshelf = 'overshelf' in name.lower()
            is_fridge = 'fridge' in name.lower()
            is_appliance = is_fridge or 'ice' in name.lower()
            is_shelf = 'shelf' in name.lower() and not is_overshelf

            best_cand_overall = None
            survival_levels = [
                {'clr': 800.0 if is_fridge else 0.0, 'nav_buf': 280.0, 'penalty': 0},
                {'clr': 400.0 if is_fridge else 0.0, 'nav_buf': 180.0, 'penalty': 10000},
                {'clr': 50.0 if is_fridge else 0.0, 'nav_buf': 50.0, 'penalty': 25000},
                {'clr': 0.0, 'nav_buf': 0.0, 'penalty': 80000}
            ]

            current_rails, all_phys = self.get_rails(allow_virtual=is_overshelf)
            phys_lines = [LineString([w['p1'], w['p2']]) for w in all_phys]
            all_cands = []

            for level in survival_levels:
                if not is_appliance and best_cand_overall: break
                for rail in current_rails:
                    orientations = [0] if is_appliance else [0, 90]
                    for ori in orientations:
                        span, depth = (max(size), min(size)) if ori == 0 else (min(size), max(size))
                        d_wall = depth / 2 + self.gap
                        t_start, t_end = span / 2 + self.gap, rail['len'] - span / 2 - self.gap
                        if t_start > t_end: continue

                        for t in np.linspace(t_start, t_end, num=max(2, int(rail['len'] / 50))):
                            pos = rail['p1'] + rail['n'] * d_wall + rail['u'] * t
                            body_p, clear_p = self.create_polys_vector(pos, rail['u'], rail['n'], span, depth,
                                                                       level['clr'], is_fridge)

                            if self.engine.is_valid_placement(body_p, clear_p, self.placed_polys,
                                                              self.placed_clearances, nav_buf=level['nav_buf']):
                                score = 0 - level['penalty']
                                expanded = body_p.buffer(15.0)


                                if is_appliance:
                                    if sum(1 for line in phys_lines if expanded.intersects(line)) >= 2: score += 70000
                                    obs_union = unary_union(self.placed_polys + [body_p]).buffer(0.1).buffer(-0.1)
                                    passable = self.engine.room_poly.difference(obs_union).buffer(-350.0)
                                    if passable.is_empty: score -= 100000
                                    score += np.linalg.norm(pos - self.engine.door_center_coords) * 5


                                else:
                                    obs_curr = unary_union(self.placed_polys).buffer(0.1)
                                    probe_dist = depth / 2 + 250.0
                                    f_blocked = not self.engine.room_poly.contains(
                                        Point(pos + rail['n'] * probe_dist)) or obs_curr.intersects(
                                        Point(pos + rail['n'] * probe_dist))
                                    b_blocked = not self.engine.room_poly.contains(
                                        Point(pos - rail['n'] * probe_dist)) or obs_curr.intersects(
                                        Point(pos - rail['n'] * probe_dist))
                                    if f_blocked and b_blocked: score -= 80000

                                    for info in self.placed_items_info:
                                        if 'fridge' in info['name'].lower():
                                            vec = info['center'] - pos
                                            if abs(np.dot(vec, info['u'])) > info['span'] / 2 and expanded.intersects(
                                                    unary_union(self.placed_polys)):
                                                score += 45000


                                    for info in self.placed_items_info:
                                        if np.dot(info['n'], rail['n']) > 0.99 and np.linalg.norm(
                                                info['center'] - pos) < 3000:
                                            score += 15000


                                    for info in self.placed_items_info:
                                        dist_val = np.linalg.norm(info['center'] - pos) - (info['span'] + span) / 2
                                        if 10.0 < dist_val < 350.0: score -= 50000

                                    if ori == 0: score += 30000
                                    score += np.linalg.norm(pos - self.engine.door_center_coords) * 10
                                    if rail['type'] in ['wall', 'alignment_flush_rail']: score += 20000
                                    chain_bonus = sum(1 for p in self.placed_shelves if expanded.intersects(p)) * 35000
                                    score += chain_bonus

                                all_cands.append(
                                    {'pos': pos, 'u': rail['u'], 'n': rail['n'], 'ori': ori, 'body': body_p,
                                     'clear': clear_p, 'score': score, 'clr': level['clr']})

                if not is_appliance and all_cands:
                    best_cand_overall = max(all_cands, key=lambda x: x['score'])
                    break

            if is_appliance and all_cands:
                best_cand_overall = max(all_cands, key=lambda x: x['score'])

            if best_cand_overall:
                bc = best_cand_overall
                ang_base = math.degrees(math.atan2(bc['u'][1], bc['u'][0])) if bc['ori'] == 0 else math.degrees(
                    math.atan2(bc['n'][1], bc['n'][0]))
                if size[0] < size[1]: ang_base -= 90
                self.placed_items[name] = {'center': [round(bc['pos'][0], 2), round(bc['pos'][1], 2)],
                                           'angle': round(ang_base % 360, 2), 'clr_depth': bc['clr']}
                self.placed_polys.append(bc['body'])
                if bc['clear']: self.placed_clearances.append(bc['clear'])
                if not is_appliance: self.placed_shelves.append(bc['body'])
                self.placed_items_info.append(
                    {'name': name, 'center': bc['pos'], 'span': max(size) if bc['ori'] == 0 else min(size),
                     'depth': min(size) if bc['ori'] == 0 else max(size), 'u': bc['u'], 'n': bc['n']})
                print(f"{name} 排列成功")
            else:
                return False
        return True