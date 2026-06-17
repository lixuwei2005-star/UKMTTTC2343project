#!/usr/bin/env python3
"""Generate the 6 shelf QR codes used by the Gazebo qr_signs models."""
import json
import os
import sys

import qrcode

SHELF_PAYLOADS = {
    "shelf_01": {"shelf": "shelf_01", "status": "OK",          "item": "Electronics", "count": 42},
    "shelf_02": {"shelf": "shelf_02", "status": "OK",          "item": "Apparel",     "count": 38},
    "shelf_03": {"shelf": "shelf_03", "status": "WRONG_ITEM",  "item": "Books",       "count": 15, "note": "Should be Toys"},
    "shelf_04": {"shelf": "shelf_04", "status": "OK",          "item": "Hardware",    "count": 50},
    "shelf_05": {"shelf": "shelf_05", "status": "EMPTY",       "item": "-",           "count": 0},
    "shelf_06": {"shelf": "shelf_06", "status": "OK",          "item": "Groceries",   "count": 28},
}

OUT_DIR = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "models", "qr_signs", "materials", "textures",
))


def main() -> int:
    os.makedirs(OUT_DIR, exist_ok=True)
    for shelf_id, payload in SHELF_PAYLOADS.items():
        qr = qrcode.QRCode(
            version=None,
            error_correction=qrcode.constants.ERROR_CORRECT_H,
            box_size=10,
            border=2,
        )
        qr.add_data(json.dumps(payload, separators=(",", ":")))
        qr.make(fit=True)
        img = qr.make_image(fill_color="black", back_color="white")
        out_path = os.path.join(OUT_DIR, f"qr_{shelf_id}.png")
        img.save(out_path)
        print(f"wrote {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
