import os
from src.data_parser import parse_problem_data
from src.geometry import GeometryEngine
from src.algorithm import LayoutOptimizer
from src.visualizer import FloorPlanVisualizer


def run_layout_pipeline(json_file_path, output_image_path=None):
    print(f"正在处理任务: {os.path.basename(json_file_path)} ")

    data = parse_problem_data(json_file_path)
    engine = GeometryEngine(data)
    optimizer = LayoutOptimizer(engine, data['items'])

    is_feasible = optimizer.solve()

    print("\n提交输出结果：")
    print(f"是否可行: {'是' if is_feasible else '否'}")
    for name, info in optimizer.placed_items.items():
        print(f"{name}: 中心点 {info['center']}, 旋转角度 {info['angle']}°")

    if len(optimizer.placed_items) > 0:
        visualizer = FloorPlanVisualizer(engine, optimizer)
        if output_image_path:
            os.makedirs(os.path.dirname(output_image_path), exist_ok=True)
            visualizer.draw(save_path=output_image_path)
            print("布局图已成功保存，请去查看！")
        else:
            visualizer.draw()
    else:
        print("没有任何物品被放置，无法生成图片。")


if __name__ == '__main__':
    test_file = 'data/example4.json'
    save_img = 'output/4.png'

    run_layout_pipeline(test_file, output_image_path=save_img)