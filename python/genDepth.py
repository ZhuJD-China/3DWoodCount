import sys
import torch
import torch.nn.functional as F
import numpy as np
import cv2
import time
import json
import matplotlib
matplotlib.use('Agg')

from pathlib import Path
from LightGlue.lightglue import LightGlue, SuperPoint, DISK
from LightGlue.lightglue.utils import load_image, rbd
from LightGlue.lightglue import viz2d
from CREStereo.nets import Model

device = 'cuda'
SCRIPT_DIR = Path(__file__).resolve().parent


def inference1(left, right, model, n_iter=20):
    imgL = left.transpose(2, 0, 1)
    imgR = right.transpose(2, 0, 1)
    imgL = np.ascontiguousarray(imgL[None, :, :, :])
    imgR = np.ascontiguousarray(imgR[None, :, :, :])

    imgL = torch.tensor(imgL.astype("float32")).to(device)
    imgR = torch.tensor(imgR.astype("float32")).to(device)

    imgL_dw4 = F.interpolate(
        imgL,
        size=(imgL.shape[2] // 4, imgL.shape[3] // 4),
        mode="bilinear",
        align_corners=True,
    )
    imgR_dw4 = F.interpolate(
        imgR,
        size=(imgL.shape[2] // 4, imgL.shape[3] // 4),
        mode="bilinear",
        align_corners=True,
    )

    imgL_dw2 = F.interpolate(
        imgL,
        size=(imgL.shape[2] // 2, imgL.shape[3] // 2),
        mode="bilinear",
        align_corners=True,
    )
    imgR_dw2 = F.interpolate(
        imgR,
        size=(imgL.shape[2] // 2, imgL.shape[3] // 2),
        mode="bilinear",
        align_corners=True,
    )

    with torch.inference_mode():
        pred_flow_dw4 = model(imgL_dw4, imgR_dw4, iters=n_iter, flow_init=None)
        pred_flow_dw2 = model(imgL_dw2, imgR_dw2, iters=n_iter, flow_init=pred_flow_dw4)

        pred_flow = model(imgL, imgR, iters=n_iter, flow_init=pred_flow_dw2)
    pred_disp = torch.squeeze(pred_flow[:, 0, :, :]).cpu().detach().numpy()

    return pred_disp


def genDepth(datasetDir, groupId, nImgs, model):
    # -- get config
    # fs = cv2.FileStorage("config.yaml", cv2.FILE_STORAGE_READ)

    # files = fs.getNode("sub_dirs")
    # subDirs = [datasetDir+files.at(i).string() for i in range(cams)]
    subDir = datasetDir + str(groupId) + "/"
    print(subDir)

    # nImgs = fs.getNode("img_names").size()

    # evalW = int(fs.getNode("dw").real())
    # evalH = int(fs.getNode("dh").real())
    evalW = 2048
    evalH = 1536

    #-- loop
    # for subDir in subDirs:
    if(True):
        # subDir = subDirs[groupId]
        for ni in range(1, nImgs):
            dir = subDir + str(ni)+str(ni+1)+"/"
            print("processing: \""+dir+"\"")

            # -- load imgs
            left_img = cv2.imread(dir+"rl.jpg")
            right_img = cv2.imread(dir+"rr.jpg")

            #-- inference
            imgL = cv2.resize(left_img, (evalW, evalH),
                              interpolation=cv2.INTER_AREA)
            imgR = cv2.resize(right_img, (evalW, evalH),
                              interpolation=cv2.INTER_AREA)
            t = time.time()
            pred = inference1(imgL, imgR, model, n_iter=10)
            print("infer time:", time.time()-t)

            # -- save result
            cv2.imwrite(dir+"disp.tiff", pred)

            disp_vis = (pred - pred.min()) / (pred.max() - pred.min()) * 255.0
            disp_vis = disp_vis.astype("uint8")
            disp_vis = cv2.applyColorMap(disp_vis, cv2.COLORMAP_TURBO)

            combined_img = np.hstack((imgL, disp_vis))
            # cv2.imshow("disparity", combined_img)
            cv2.imwrite(dir+"disp_color.jpg", combined_img)
            # cv2.waitKey(1)




def inference2(dir1, dir2, extractor, matcher):
    image0 = load_image(Path(dir1) / 'rl.jpg')
    image1 = load_image(Path(dir2) / 'rl.jpg')

    feats0 = extractor.extract(image0.to(device))
    feats1 = extractor.extract(image1.to(device))
    matches01 = matcher({'image0': feats0, 'image1': feats1})
    feats0, feats1, matches01 = [
        rbd(x) for x in [feats0, feats1, matches01]]  # remove batch dimension

    kpts0, kpts1, matches = feats0['keypoints'], feats1['keypoints'], matches01['matches']
    m_kpts0, m_kpts1 = kpts0[matches[..., 0]], kpts1[matches[..., 1]]

    return [m_kpts0.cpu().detach().numpy(), m_kpts1.cpu().detach().numpy()]


def match_(datasetDir, groupId, nImgs):
    # -- load model
    torch.set_grad_enabled(False)
    device = torch.device('cuda' if torch.cuda.is_available()
                          else 'cpu')  # 'mps', 'cpu'

    extractor = SuperPoint(model_path=str(SCRIPT_DIR / "LightGlue/weights/superpoint_v1.pth"),
                           max_num_keypoints=2048).eval().to(device)  # load the extractor
    matcher = LightGlue(model_path=str(SCRIPT_DIR / "LightGlue/weights/superpoint_lightglue.pth"),
                        features='superpoint').eval().to(device)

    # -- get config
    fs = cv2.FileStorage("config.yaml", cv2.FILE_STORAGE_READ)
    # datasetDir = fs.getNode("dataset_dir").string()

    # files = fs.getNode("sub_dirs")
    # subDirs = [datasetDir+files.at(i).string() for i in range(files.size())]
    subDirs = [f"{datasetDir}{i+1}/" for i in range(groupId)]
    subDir = datasetDir + str(groupId) + "/"

    # nImgs = fs.getNode("img_names").size()

    # -- loop: inter group
    # for ni in range(1, len(subDirs)):
    if(groupId != 1):
        ni = groupId - 1
        for i in range(1, nImgs):
            dir1 = subDirs[ni-1] + str(i)+str(i+1)+"/"
            dir2 = subDirs[ni] + str(i)+str(i+1)+"/"
            
            print("processing: \""+dir2+"\"")

            result = inference2(dir1, dir2, extractor, matcher)
        
            s = cv2.FileStorage(dir2+"match_inter.yaml", cv2.FileStorage_WRITE)
            s.write("pts1", result[0])
            s.write("pts2", result[1])

    # -- loop: intra group
    # for subDir in subDirs:
    if(True):
        for ni in range(2, nImgs):
            dir1 = subDir + str(ni-1)+str(ni)+"/"
            dir2 = subDir + str(ni)+str(ni+1)+"/"
            print("processing: \""+dir2+"\"")

            result = inference2(dir1, dir2, extractor, matcher)

            s = cv2.FileStorage(dir2+"match_intra.yaml", cv2.FileStorage_WRITE)
            s.write("pts1", result[0])
            s.write("pts2", result[1])


def convertMask(datasetDir, groupId, nImgs):
    # -- get config
    # fs = cv2.FileStorage("config.yaml", cv2.FILE_STORAGE_READ)
    # datasetDir = fs.getNode("dataset_dir").string()

    # files = fs.getNode("sub_dirs")
    # subDirs = [datasetDir+files.at(i).string() for i in range(files.size())]
    subDir = datasetDir + str(groupId) + "/"

    # nImgs = fs.getNode("img_names").size()

    # -- loop: intra group
    # for subDir in subDirs:
    if(True):
        # subDir = subDirs[groupId]
        for ni in range(1, nImgs):
            dir = subDir + str(ni)+str(ni+1)+"/"
            print("processing: \""+dir+"\"")

            ndata = 0
            with open(dir+"c.json") as jf:
                data = json.load(jf)
                if not data:
                    s = cv2.FileStorage(dir+"mask.yaml", cv2.FileStorage_WRITE)
                    s.write("N", 0)
                    continue
                ndata = len(data)
                print(ndata)

                s = cv2.FileStorage(dir+"mask.yaml", cv2.FileStorage_WRITE)
                s.write("N", ndata)
                for i in range(0,ndata):
                    s.write("mask"+str(i), np.array(data[i]["points_uv"]))

def processGroup(baseDir, groupId, cams):
    # -- load model
    model_path = SCRIPT_DIR / "CREStereo/models/crestereo_eth3d.pth"

    model = Model(max_disp=256, mixed_precision=True, test_mode=True)
    model.load_state_dict(torch.load(str(model_path), map_location="cpu"), strict=True)
    model.to(device)
    model.eval()

    genDepth(baseDir, groupId, cams, model)
    print("mathcing...")
    match_(baseDir, groupId, cams)
    print("converting...")
    convertMask(baseDir, groupId, cams)
    torch.cuda.empty_cache()

def usage():
    print("Usage: genDepth.py baseDir groupID camNum");
    sys.exit(1)

if __name__ == '__main__':
    argc = len(sys.argv)
    if argc != 4:
        usage()
    try:
        baseDir = sys.argv[1]
        groupID = int(sys.argv[2])
        cams = int(sys.argv[3])
    except ValueError as e:  
        # 如果转换失败，打印错误信息  
        print("无法将参数转换为整数:", e)  
        usage()
    print(baseDir)
    print(groupID)
    print(cams)
    processGroup(baseDir, groupID, cams)
