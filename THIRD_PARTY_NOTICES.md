# Third-party notices

This repository integrates or derives code and model assets from the following projects. Their upstream licenses and model terms continue to apply:

- YOLOv5 / TensorRTx: https://github.com/wang-xinyu/tensorrtx and https://github.com/ultralytics/yolov5
- CREStereo: https://github.com/megvii-research/CREStereo
- LightGlue: https://github.com/cvg/LightGlue
- EfficientLoFTR: https://github.com/zju3dv/EfficientLoFTR
- Selective-IGEV / IGEV Stereo family: upstream stereo-matching implementation and weights
- RapidXML: bundled header-only XML parser
- OpenCV 4.10: https://opencv.org/
- NVIDIA CUDA and TensorRT: subject to NVIDIA software licenses

The Apache-2.0 license at the repository root applies to the original project code where the project owner has the right to license it. It does not replace third-party licenses or grant redistribution rights for proprietary native libraries.

Before public or commercial redistribution, confirm the provenance and redistribution permission for:

- `native/x86_64/libgm.so`
- `native/x86_64/libgl.so`
- `model/*.engine`
- pretrained `*.pth` and `*.ckpt` files
