import matplotlib.pyplot as plt
from shapely.affinity import rotate, translate
from shapely.geometry import Polygon


class FloorPlanVisualizer:
    def __init__(self, engine, optimizer):
        self.engine = engine
        self.optimizer = optimizer

    def draw(self, save_path=None):
        fig, ax = plt.subplots(figsize=(12, 12))

        room_x, room_y = self.engine.room_poly.exterior.xy
        ax.fill(room_x, room_y, alpha=0.1, color='gray')
        ax.plot(room_x, room_y, color='black', linewidth=2.5, label='Room Boundary')

        if self.engine.door_obstacle:
            door_x, door_y = self.engine.door_obstacle.exterior.xy
            ax.fill(door_x, door_y, alpha=0.3, color='red', label='Door Clearance')
            ax.plot(door_x, door_y, color='red', linestyle='--', linewidth=1.5)

        colors = plt.cm.tab10.colors
        color_idx = 0

        for name, info in self.optimizer.placed_items.items():
            center = info['center']
            angle = info['angle']
            L, W = self.optimizer.items[name]
            dx, dy = L / 2, W / 2

            base_poly = Polygon([(-dx, -dy), (dx, -dy), (dx, dy), (-dx, dy)])
            rotated = rotate(base_poly, angle, origin=(0, 0))
            final_poly = translate(rotated, xoff=center[0], yoff=center[1])

            x, y = final_poly.exterior.xy
            c = colors[color_idx % len(colors)]

            ax.fill(x, y, alpha=0.7, color=c, edgecolor='black', linewidth=1.5)

            ax.text(center[0], center[1], name, fontsize=9, fontweight='bold',
                    ha='center', va='center',
                    bbox=dict(facecolor='white', alpha=0.8, edgecolor='none', pad=2))

            color_idx += 1

        ax.set_aspect('equal')
        ax.set_title("2D Layout Optimization Result", fontsize=16, fontweight='bold', pad=20)
        ax.set_xlabel("X Coordinate (mm)")
        ax.set_ylabel("Y Coordinate (mm)")
        ax.legend(loc='upper right')

        plt.grid(True, linestyle=':', alpha=0.6)

        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"布局平面图已成功保存至: {save_path}")
        else:
            plt.show()