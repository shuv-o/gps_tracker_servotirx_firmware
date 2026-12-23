#!/usr/bin/env python3
"""Firmware signing for OTA (web portal docs/E2EE_PROTOCOL.md §8.4).

Firmware runs with the tracker's private keys, so only images signed with the offline
firmware signing key FS are installed over the air. This tool runs on the release
manager's machine - the private key never goes to the portal, the broker or git.

  keygen  --out ~/.servotrix/fw-signing-key.pem
          create FS (P-256), file mode 0600; prints FS.pub (base64url, 65 bytes SEC1)
          for include/fw_signing_keys.h and the portal's FW_SIGNING_KEYS
  pubkey  --key <pem>                         print FS.pub again
  sign    <firmware.bin> --key <pem>          write <firmware.bin>.sig.json
  verify  <firmware.bin> [--pub <b64u>...]    check a manifest against the image
  car     <profile.json>... --key <pem>       write <profile>.signed.json {"p","sig"}: the args
          of "car set" (web portal docs/CAR_PROFILES.md). Signed bytes: tlv("svx-car-v1", p).
          Check a profile first with the portal's tools/car_profile.py check

Signed bytes: tlv("svx-fw-v1", fw, hw, version, sha256(image), u64(size)) where
tlv = u16be(len(label)) || label || sum(u16be(len(f)) || f), integers u64be.
fw / hw / version come from include/fw_version.h and must also appear inside the image
(guards against signing a binary built from another version).

Needs the `cryptography` package (e.g. the web portal's venv:
../servotrix_gps_tracker_webportal/.venv/bin/python tools/fw_sign.py ...).
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import re
import struct
import sys
from pathlib import Path

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature, encode_dss_signature

ROOT = Path(__file__).resolve().parent.parent
LABEL = "svx-fw-v1"
CAR_LABEL = "svx-car-v1"
CAR_MAX_BYTES = 2816
MANIFEST_V = 1


def b64u(b: bytes) -> str:
    return base64.urlsafe_b64encode(b).rstrip(b"=").decode()


def b64u_decode(s: str) -> bytes:
    return base64.urlsafe_b64decode(s + "=" * (-len(s) % 4))


def tlv(label: str, *fields: bytes | str | int) -> bytes:
    out = bytearray()
    for f in (label, *fields):
        raw = struct.pack(">Q", f) if isinstance(f, int) else f.encode() if isinstance(f, str) else bytes(f)
        if len(raw) > 0xFFFF:
            raise ValueError("tlv field too long")
        out += struct.pack(">H", len(raw)) + raw
    return bytes(out)


def signed_bytes(fw: str, hw: str, version: str, sha256: bytes, size: int) -> bytes:
    return tlv(LABEL, fw, hw, version, sha256, size)


def pub_b64u(key: ec.EllipticCurvePrivateKey) -> str:
    raw = key.public_key().public_bytes(serialization.Encoding.X962, serialization.PublicFormat.UncompressedPoint)
    return b64u(raw)


def load_key(path: str) -> ec.EllipticCurvePrivateKey:
    p = Path(path).expanduser()
    if p.stat().st_mode & 0o077:
        sys.exit(f"{p}: permissions too open (chmod 600)")
    key = serialization.load_pem_private_key(p.read_bytes(), password=None)
    if not isinstance(key, ec.EllipticCurvePrivateKey) or key.curve.name != "secp256r1":
        sys.exit("not a P-256 private key")
    return key


def fw_header() -> dict[str, str]:
    text = (ROOT / "include" / "fw_version.h").read_text()
    out = {}
    for name in ("FW_NAME", "FW_VERSION", "HW_REVISION"):
        m = re.search(rf'#define\s+{name}\s+"([^"]+)"', text)
        if not m:
            sys.exit(f"{name} not found in include/fw_version.h")
        out[name] = m.group(1)
    if not re.fullmatch(r"\d{1,5}\.\d{1,5}\.\d{1,5}", out["FW_VERSION"]):
        sys.exit("FW_VERSION must be x.y.z (numbers only)")
    return out


def cmd_keygen(a: argparse.Namespace) -> None:
    p = Path(a.out).expanduser()
    if p.exists():
        sys.exit(f"{p} exists - refusing to overwrite a signing key")
    p.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    key = ec.generate_private_key(ec.SECP256R1())
    pem = key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption())
    fd = os.open(p, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "wb") as f:
        f.write(pem)
    print(f"private key: {p} (0600) - back it up offline; losing it means no more OTA updates")
    print(f"FS.pub: {pub_b64u(key)}")


def cmd_pubkey(a: argparse.Namespace) -> None:
    print(pub_b64u(load_key(a.key)))


def car_signed_bytes(text: bytes) -> bytes:
    return tlv(CAR_LABEL, text)


def car_text(profile: dict) -> bytes:
    """Compact JSON. Refuses what the tracker would refuse for safety: only plain reads."""
    for r in profile["req"]:
        if not re.fullmatch(r"(01|21)[0-9A-F]{2}|22[0-9A-F]{4}", r["q"]):
            raise ValueError(f"question {r['q']!r} is not a plain read")
    text = json.dumps(profile, separators=(",", ":"), ensure_ascii=False).encode()
    if len(text) > CAR_MAX_BYTES:
        raise ValueError(f"{len(text)} bytes, at most {CAR_MAX_BYTES}")
    return text


def cmd_car(a: argparse.Namespace) -> None:
    texts = []
    for name in a.profile:  # all of them must be good before anything is signed
        try:
            texts.append(car_text(json.loads(Path(name).read_text())))
        except (ValueError, KeyError, TypeError) as exc:
            sys.exit(f"{name}: {exc}")
    key = load_key(a.key)
    for name, text in zip(a.profile, texts):
        r, s = decode_dss_signature(key.sign(car_signed_bytes(text), ec.ECDSA(hashes.SHA256())))
        out = Path(name).with_suffix(".signed.json")
        sig = b64u(r.to_bytes(32, "big") + s.to_bytes(32, "big"))
        out.write_text(json.dumps({"p": b64u(text), "sig": sig}) + "\n")
        print(f"signed {len(text)} bytes -> {out}")


def cmd_sign(a: argparse.Namespace) -> None:
    image = Path(a.image).read_bytes()
    h = fw_header()
    for name in ("FW_NAME", "FW_VERSION", "HW_REVISION"):
        if h[name].encode() not in image:
            sys.exit(f'{name} "{h[name]}" is not inside {a.image} - rebuild after changing fw_version.h')
    key = load_key(a.key)
    digest = hashlib.sha256(image).digest()
    msg = signed_bytes(h["FW_NAME"], h["HW_REVISION"], h["FW_VERSION"], digest, len(image))
    r, s = decode_dss_signature(key.sign(msg, ec.ECDSA(hashes.SHA256())))
    sig = r.to_bytes(32, "big") + s.to_bytes(32, "big")
    manifest = {
        "v": MANIFEST_V,
        "fw": h["FW_NAME"],
        "hw": h["HW_REVISION"],
        "version": h["FW_VERSION"],
        "size": len(image),
        "sha256": digest.hex(),
        "sig": b64u(sig),
        "key": pub_b64u(key)[:16],
    }
    out = Path(a.image + ".sig.json")
    out.write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"signed {h['FW_NAME']} {h['FW_VERSION']} ({h['HW_REVISION']}), {len(image)} bytes -> {out}")


def verify_manifest(manifest: dict, image: bytes, pubs: list[str]) -> str | None:
    """None when valid, else the reason."""
    if manifest.get("v") != MANIFEST_V:
        return "unknown manifest version"
    if manifest.get("size") != len(image) or manifest.get("sha256") != hashlib.sha256(image).hexdigest():
        return "image does not match the manifest (size / sha256)"
    sig = b64u_decode(manifest["sig"])
    if len(sig) != 64:
        return "bad signature length"
    msg = signed_bytes(
        manifest["fw"], manifest["hw"], manifest["version"], bytes.fromhex(manifest["sha256"]), manifest["size"]
    )
    der = encode_dss_signature(int.from_bytes(sig[:32], "big"), int.from_bytes(sig[32:], "big"))
    for p in pubs:
        pub = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), b64u_decode(p))
        try:
            pub.verify(der, msg, ec.ECDSA(hashes.SHA256()))
            return None
        except InvalidSignature:
            continue
    return "signature does not verify with any given key"


def header_pubkeys() -> list[str]:
    text = (ROOT / "include" / "fw_signing_keys.h").read_text()
    return re.findall(r'"([A-Za-z0-9_-]{87})"', text)


def cmd_verify(a: argparse.Namespace) -> None:
    image = Path(a.image).read_bytes()
    manifest = json.loads(Path(a.image + ".sig.json").read_text())
    pubs = a.pub or header_pubkeys()
    err = verify_manifest(manifest, image, pubs)
    if err:
        sys.exit(f"INVALID: {err}")
    print(f"valid: {manifest['fw']} {manifest['version']} ({manifest['hw']}), {manifest['size']} bytes")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    k = sub.add_parser("keygen")
    k.add_argument("--out", required=True)
    k.set_defaults(fn=cmd_keygen)
    p = sub.add_parser("pubkey")
    p.add_argument("--key", required=True)
    p.set_defaults(fn=cmd_pubkey)
    s = sub.add_parser("sign")
    s.add_argument("image")
    s.add_argument("--key", required=True)
    s.set_defaults(fn=cmd_sign)
    c = sub.add_parser("car")
    c.add_argument("profile", nargs="+")
    c.add_argument("--key", required=True)
    c.set_defaults(fn=cmd_car)
    v = sub.add_parser("verify")
    v.add_argument("image")
    v.add_argument("--pub", action="append", help="FS.pub base64url (default: include/fw_signing_keys.h)")
    v.set_defaults(fn=cmd_verify)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
