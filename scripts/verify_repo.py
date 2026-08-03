#!/usr/bin/env python3
import argparse
import hashlib
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
LFS_SIGNATURE = b"version https://git-lfs.github.com/spec/v1"

REQUIRED_FILES = {
    "model/wood.engine": 10_000_000,
    "model/unet.engine": 5_000_000,
    "native/x86_64/libgm.so": 1_000_000,
    "native/x86_64/libgl.so": 10_000,
    "python/CREStereo/models/crestereo_eth3d.pth": 10_000_000,
    "python/SelectiveIGEV/middlebury_finetune.pth": 40_000_000,
    "python/SelectiveIGEV/weights/mobilenetv2_100_ra-b33bc2c4.pth": 10_000_000,
    "python/LightGlue/weights/superpoint_v1.pth": 1_000_000,
    "python/LightGlue/weights/superpoint_lightglue.pth": 30_000_000,
    "python/EfficientLoFTR/weights/eloftr_outdoor.ckpt": 100_000_000,
    "third_party/opencv/lib/libopencv_core.so.4.10.0": 10_000_000,
}

EXPECTED_SHA256 = {
    "model/unet.engine": "df7a9f7b192ca1a6e2f570cc1ce327f740fe3b4dda4a9180f86cfc3eb5abd636",
    "model/wood.engine": "4cccc1d5b1ee0ab3704cc608af6f54739e723d0b326b185979567a85e65648ee",
    "native/x86_64/libgl.so": "77768f458c9c72bb3fae970a24d7928a4af112c7126b9a08123e047b7e9ddc27",
    "native/x86_64/libgm.so": "1d10d57d42fc246e356c674e8b06b8a360914221ea38eca680805e20baef3e3f",
    "python/CREStereo/models/crestereo_eth3d.pth": "2271ab615015a73edd4759b0f7b25a4d82ffb654270b92d3811237da3d63aa6d",
    "python/EfficientLoFTR/weights/eloftr_outdoor.ckpt": "0af6291141c736e75e94b7f8aae4399b77c7731b3f08758212b2cfe370188878",
    "python/LightGlue/weights/superpoint_lightglue.pth": "6ff7040d0a497fc6639337946d7538dae07428c18f77a067a0b5a960e7cc551a",
    "python/LightGlue/weights/superpoint_v1.pth": "52b6708629640ca883673b5d5c097c4ddad37d8048b33f09c8ca0d69db12c40e",
    "python/SelectiveIGEV/middlebury_finetune.pth": "ce019e97bbe8d806765cc9189399388393e400cbbf197bdece82acd4d9250798",
    "python/SelectiveIGEV/weights/mobilenetv2_100_ra-b33bc2c4.pth": "b33bc2c4319407fabd894326c3c758959c2c21fbc1cbac888cad6aa9f017cf2a",
    "third_party/opencv/lib/libopencv_core.so.4.10.0": "d7a30c077b6977bf0ec2b8cb7395e6a9deef0f941a98cccfe7e7062765bae5b1",
}


def is_lfs_pointer(path: Path) -> bool:
    with path.open("rb") as stream:
        return stream.read(len(LFS_SIGNATURE)) == LFS_SIGNATURE


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--allow-lfs-pointers", action="store_true")
    args = parser.parse_args()

    errors = []
    pointers = []

    for relative, minimum_size in REQUIRED_FILES.items():
        path = ROOT / relative
        if not path.is_file():
            errors.append(f"missing: {relative}")
            continue
        if is_lfs_pointer(path):
            pointers.append(relative)
            if not args.allow_lfs_pointers:
                errors.append(f"LFS content not downloaded: {relative}")
            continue
        if path.stat().st_size < minimum_size:
            errors.append(f"unexpectedly small: {relative} ({path.stat().st_size} bytes)")
            continue
        expected_hash = EXPECTED_SHA256.get(relative)
        if expected_hash and sha256(path) != expected_hash:
            errors.append(f"SHA-256 mismatch: {relative}")

    for side in ("left", "right"):
        images = sorted((ROOT / "examples/sample_data" / side / "1").glob("*.jpg"))
        calibration = sorted((ROOT / "examples/calibration" / side).glob("*.xml"))
        if len(images) != 9:
            errors.append(f"expected 9 {side} sample images, found {len(images)}")
        if len(calibration) < 17:
            errors.append(f"expected at least 17 {side} calibration XML files, found {len(calibration)}")

    if pointers:
        print(f"Git LFS pointers present: {len(pointers)}")
    if errors:
        print("Repository verification failed:", file=sys.stderr)
        for error in errors:
            print(f"- {error}", file=sys.stderr)
        return 1

    print("Repository assets and sample layout look complete.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
