#!/usr/bin/env python3
import argparse
import json
from pathlib import Path
import time
import uuid

import paho.mqtt.client as mqtt


ROOT = Path(__file__).resolve().parents[1]
CAMERAS = {
    "left": [
        "DA3006004.jpg",
        "DA3006038.jpg",
        "DA0277398.jpg",
        "DA3005984.jpg",
        "DA1991297.jpg",
        "DA3006065.jpg",
        "DA1991232.jpg",
        "DA3006054.jpg",
        "DA1991313.jpg",
    ],
    "right": [
        "DA3006085.jpg",
        "DA3006093.jpg",
        "DA1991405.jpg",
        "DA3006055.jpg",
        "DA1991379.jpg",
        "DA3006029.jpg",
        "DA3006068.jpg",
        "DA3006043.jpg",
        "DA1991345.jpg",
    ],
}


def build_payload(side: str, dataset_root: Path, calibration_root: Path, groups: int) -> dict:
    dataset = (dataset_root / side).resolve()
    calibration = (calibration_root / side).resolve()
    return {
        "uuid": f"demo-{side}-{uuid.uuid4().hex[:8]}",
        "wagonId": f"DEMO-WOOD-{side.upper()}",
        "datasetDir": str(dataset),
        "resultDir": str(dataset),
        "groups": groups,
        "width": 4024,
        "height": 3036,
        "dw": 1006,
        "dh": 759,
        "minD": 0.3,
        "maxD": 2.0,
        "minMatch": 50,
        "minFit": 50,
        "imgNames": CAMERAS[side],
        "calibDir": str(calibration),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Submit the bundled 3D wood demo through MQTT")
    parser.add_argument("--side", choices=("left", "right", "both"), default="left")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--groups", type=int, default=1)
    parser.add_argument("--dataset", type=Path, default=ROOT / "examples/sample_data")
    parser.add_argument("--calibration", type=Path, default=ROOT / "examples/calibration")
    parser.add_argument("--delay", type=float, default=1.0)
    args = parser.parse_args()

    sides = ("left", "right") if args.side == "both" else (args.side,)
    client = mqtt.Client(client_id=f"3dwood-demo-{uuid.uuid4().hex[:8]}")
    client.connect(args.host, args.port, keepalive=60)
    client.loop_start()

    try:
        for side in sides:
            payload = build_payload(side, args.dataset, args.calibration, args.groups)
            missing = [name for name in payload["imgNames"] if not (args.dataset / side / "1" / name).is_file()]
            if missing:
                raise FileNotFoundError(f"Missing {side} images: {missing}")
            info = client.publish("wyzl/wpp/group_all", json.dumps(payload), qos=1)
            info.wait_for_publish()
            print(json.dumps(payload, ensure_ascii=False, indent=2))
            print(f"Published {side} demo to wyzl/wpp/group_all")
            time.sleep(args.delay)
    finally:
        client.loop_stop()
        client.disconnect()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
