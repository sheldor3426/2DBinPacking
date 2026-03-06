import json
import math


def parse_problem_data(filepath):

    with open(filepath, 'r', encoding='utf-8') as f:
        data = json.load(f)

    boundary = data.get('boundary', [])
    door = data.get('door', [])
    is_open_inward = data.get('isOpenInward', False)
    algo_to_place = data.get('algoToPlace', {})

    door_width = 0.0
    if len(door) == 2:
        p1, p2 = door[0], door[1]
        door_width = math.hypot(p1[0] - p2[0], p1[1] - p2[1])

    return {
        'boundary': boundary,
        'door': door,
        'door_width': door_width,
        'is_open_inward': is_open_inward,
        'items': algo_to_place
    }


if __name__ == '__main__':
    test_file = '../data/example1.json'

    try:
        parsed_data = parse_problem_data(test_file)
        print("数据解析成功！\n" + "-" * 30)
        print(f"房间边界顶点数: {len(parsed_data['boundary'])} 个")
        print(f"门的位置坐标: {parsed_data['door']}")
        print(f"计算得出门宽 N: {parsed_data['door_width']:.2f}")
        print(f"是否为内开门: {parsed_data['is_open_inward']}")
        print(f"需要摆放的物品及尺寸: {parsed_data['items']}")
    except FileNotFoundError:
        print(f"找不到文件，请确认 '{test_file}' 是否存放正确。")
    except Exception as e:
        print(f"解析时发生未知错误: {e}")