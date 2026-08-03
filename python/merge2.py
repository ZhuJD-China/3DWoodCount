import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.append(str(SCRIPT_DIR / 'SelectiveIGEV'))

from types import SimpleNamespace
import glob
import numpy as np
import torch
from tqdm import tqdm
from SelectiveIGEV.igev_stereo import IGEVStereo
from SelectiveIGEV.utils.utils import InputPadder
from PIL import Image
from matplotlib import pyplot as plt
import os
import torch.nn.functional as F

import cv2
import time

from copy import deepcopy
from EfficientLoFTR.src.utils.plotting import make_matching_figure
from EfficientLoFTR.src.utils.plotting import make_matching_figure
from EfficientLoFTR.src.loftr import LoFTR, full_default_cfg, opt_default_cfg, reparameter

model_type = 'full' 
precision = 'fp16'  
_default_cfg = deepcopy(full_default_cfg)
_default_cfg['half'] = True

DEVICE = 'cuda'
os.environ['CUDA_VISIBLE_DEVICES'] = '0'

args = SimpleNamespace(save_numpy=False, mixed_precision=True, valid_iters=32, hidden_dims=[128, 128, 128], corr_implementation='reg', shared_backbone=False, corr_levels=2, corr_radius=4, n_downsample=2, slow_fast_gru=False, n_gru_layers=3, max_disp=512)

# Start memory tracking
import tracemalloc
tracemalloc.start()

def load_image(imfile, size):
    img = cv2.imread(imfile)
    img = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
    return img

def calcDepth_(datasetDir, subDir, nImgs, evalW, evalH):
    # -- load model
    print("here11")
    model = torch.nn.DataParallel(IGEVStereo(args), device_ids=[0])
    model.load_state_dict(torch.load(str(SCRIPT_DIR / "SelectiveIGEV/middlebury_finetune.pth"), map_location="cpu"))
    model = model.module
    model.to(DEVICE)
    model.eval()

    # -- loop
    for ni in range(1, nImgs):
        dir = datasetDir + subDir + str(ni) + str(ni + 1) + "/"
        print("processing \"" + dir + "\"")

        rl_ = load_image(dir + "rl.jpg", (evalW, evalH))
        rr_ = load_image(dir + "rr.jpg", (evalW, evalH))

        rl = torch.from_numpy(rl_).permute(2, 0, 1).float()[None].to(DEVICE)
        rr = torch.from_numpy(rr_).permute(2, 0, 1).float()[None].to(DEVICE)

        padder = InputPadder(rl.shape, divis_by=32)
        image1, image2 = padder.pad(rl, rr)

        t = time.time()
        with torch.no_grad():
            pred = model(image1, image2, iters=args.valid_iters, test_mode=True)
            pred = pred.cpu().numpy()
            pred = padder.unpad(pred).squeeze()

            print("infer time:", time.time() - t)

            # -- save result
            cv2.imwrite(dir + "disp.tiff", pred)

            disp_vis = (pred - pred.min()) / (pred.max() - pred.min()) * 255.0
            disp_vis = disp_vis.astype("uint8")
            disp_vis = cv2.applyColorMap(disp_vis, cv2.COLORMAP_TURBO)

            combined_img = np.hstack((rl_, disp_vis))
            cv2.imwrite(dir + "disp_color.jpg", combined_img)

        # Clear GPU memory
        del rl_, rr_, rl, rr, pred
        torch.cuda.empty_cache()  # 清空显存

        # Track memory usage after each iteration
        print(f"Memory usage after processing {dir}: {tracemalloc.get_traced_memory()[1] / (1024 * 1024)} MB")

def inference(dir1, dir2, matcher):
    img0_raw = cv2.imread(dir1 + "rl.jpg", cv2.IMREAD_GRAYSCALE)
    img1_raw = cv2.imread(dir2 + "rl.jpg", cv2.IMREAD_GRAYSCALE)
    factor = np.array([img0_raw.shape[1], img0_raw.shape[0]], np.float32)
    img0_raw = cv2.resize(img0_raw, (img0_raw.shape[1] // 3 // 32 * 32, img0_raw.shape[0] // 3 // 32 * 32))
    img1_raw = cv2.resize(img1_raw, (img1_raw.shape[1] // 3 // 32 * 32, img1_raw.shape[0] // 3 // 32 * 32))
    factor[1] /= img0_raw.shape[0]
    factor[0] /= img0_raw.shape[1]

    if precision == 'fp16':
        img0 = torch.from_numpy(img0_raw)[None][None].half().cuda() / 255.
        img1 = torch.from_numpy(img1_raw)[None][None].half().cuda() / 255.
    else:
        img0 = torch.from_numpy(img0_raw)[None][None].cuda() / 255.
        img1 = torch.from_numpy(img1_raw)[None][None].cuda() / 255.
    batch = {'image0': img0, 'image1': img1}

    # Inference with EfficientLoFTR and get prediction
    with torch.no_grad():
        if precision == 'mp':
            with torch.autocast(enabled=True, device_type='cuda'):
                matcher(batch)
        else:
            matcher(batch)
        mkpts0 = batch['mkpts0_f'].cpu().numpy() * factor
        mkpts1 = batch['mkpts1_f'].cpu().numpy() * factor
        mconf = batch['mconf'].cpu().numpy()

    # Clear GPU memory after inference
    del img0_raw, img1_raw
    torch.cuda.empty_cache()

    # Track memory usage after inference
    print(f"Memory usage after inference: {tracemalloc.get_traced_memory()[1] / (1024 * 1024)} MB")

    return [mkpts0, mkpts1, mconf]

def match_(datasetDir, prevSubDir, subDir, nImgs):
    matcher = LoFTR(config=_default_cfg)

    matcher.load_state_dict(torch.load(str(SCRIPT_DIR / "EfficientLoFTR/weights/eloftr_outdoor.ckpt"), map_location="cpu")['state_dict'])
    matcher = reparameter(matcher)

    if precision == 'fp16':
        matcher = matcher.half()

    matcher = matcher.eval().cuda()

    # -- loop: inter group
    if prevSubDir != "":
        for i in range(1, nImgs):
            dir1 = datasetDir + prevSubDir + str(i) + str(i + 1) + "/"
            dir2 = datasetDir + subDir + str(i) + str(i + 1) + "/"

            print("processing \"" + dir2 + "\"")

            t = time.time()
            result = inference(dir1, dir2, matcher)
            print("infer time:", time.time() - t)

            s = cv2.FileStorage(dir2 + "match_inter.yaml", cv2.FileStorage_WRITE)
            s.write("pts1", result[0])
            s.write("pts2", result[1])

    # -- loop: intra group
    for ni in range(2, nImgs):
        dir1 = datasetDir + subDir + str(ni - 1) + str(ni) + "/"
        dir2 = datasetDir + subDir + str(ni) + str(ni + 1) + "/"
        print("processing \"" + dir2 + "\"")

        t = time.time()
        result = inference(dir1, dir2, matcher)
        print("infer time:", time.time() - t)

        s = cv2.FileStorage(dir2 + "match_intra.yaml", cv2.FileStorage_WRITE)
        s.write("pts1", result[0])
        s.write("pts2", result[1])

def processGroup(datasetDir, prevSubDir, subDir, nImgs, evalW, evalH):
    print("here1")
    calcDepth_(datasetDir, subDir, nImgs, evalW, evalH)
    print("here2")
    match_(datasetDir, prevSubDir, subDir, nImgs)

def usage():
    print("Usage: genDepth.py baseDir groupID camNum")
    sys.exit(1)

if __name__ == '__main__':
    argc = len(sys.argv)
    if argc != 7:
        usage()
    try:
        baseDir = sys.argv[1]
        prevSubDir = sys.argv[2]
        subDir = sys.argv[3]
        cams = int(sys.argv[4])
        width = int(sys.argv[5])
        height = int(sys.argv[6])
    except ValueError as e:  
        print("无法将参数转换为整数:", e)  
        usage()
    
    print(baseDir)
    print(cams)
    if prevSubDir == "NULL":
        processGroup(baseDir, "", subDir, cams, width, height)
    else: 
        processGroup(baseDir, prevSubDir, subDir, cams, width, height)

    # Print memory usage summary at the end
    current, peak = tracemalloc.get_traced_memory()
    print(f"Current memory usage: {current / (1024 * 1024)} MB")
    print(f"Peak memory usage: {peak / (1024 * 1024)} MB")

    tracemalloc.stop()
