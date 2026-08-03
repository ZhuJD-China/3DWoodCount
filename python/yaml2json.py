import yaml
import json

class OpencvMatrixLoader(yaml.SafeLoader):
    pass

def opencv_matrix_constructor(loader, node):
    return loader.construct_mapping(node, deep=True)

OpencvMatrixLoader.add_constructor('tag:yaml.org,2002:opencv-matrix', opencv_matrix_constructor)

def parse_opencv_matrix(opencv_matrix):
    data = opencv_matrix['data']
    rows = opencv_matrix['rows']
    cols = opencv_matrix['cols']
    return [data[i * cols:(i + 1) * cols] for i in range(rows)]

def convert_yaml_to_json(yaml_file):
    with open(yaml_file, 'r') as file:
        yaml_content = yaml.load(file, Loader=OpencvMatrixLoader)

    # 如果 `pts2d`, `pts3d` 和 `normals` 是列表，其中每个元素都是一个 `!!opencv-matrix`
    pts2d_list = yaml_content['pts2d']
    pts3d_list = yaml_content['pts3d']
    normals_list = yaml_content['normals']
    print(len(pts2d_list))
    print(len(pts3d_list))
    print(len(normals_list))

    result = {
        "data": []
    }

    # 假设 `pts2d_list`, `pts3d_list`, 和 `normals_list` 的长度是一样的
    for i in range(len(pts2d_list)):
        points_uv = parse_opencv_matrix(pts2d_list[i])
        points_xyz = parse_opencv_matrix(pts3d_list[i])
        normals = parse_opencv_matrix(normals_list[i])

        result["data"].append({
            "index": i,
            "normal": normals,
            "points_uv": points_uv,
            "points_xyz": points_xyz
        })

    return result

def save_json_to_file(json_output, output_file):
    with open(output_file, 'w') as outfile:
        json.dump(json_output, outfile, indent=4)
    print(f"JSON file has been successfully written to {output_file}")

# 主流程
yaml_file = 'points.yaml'
output_file = 'input.json'

json_output = convert_yaml_to_json(yaml_file)
save_json_to_file(json_output, output_file)
