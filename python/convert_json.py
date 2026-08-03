import numpy as np
import cv2
import json

if __name__ == '__main__':

    fs = cv2.FileStorage("points.yaml", cv2.FILE_STORAGE_READ)
    data = fs.getNode("pts3d")
    pts3d = [data.at(i).mat().tolist() for i in range(data.size())]
    data = fs.getNode("pts2d")
    pts2d = [data.at(i).mat().tolist() for i in range(data.size())]
    data = fs.getNode("normals")
    normals = [data.at(i).mat()[0].tolist() for i in range(data.size())]

    with open("input_points.json", 'w') as f:
        json.dump({"points_xyz":pts3d,"points_uv":pts2d,"normals":normals}, f, indent=2)
