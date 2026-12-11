Import("env")
import os
import subprocess

try:
    git_hash = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"]).decode("ascii").strip()
except Exception as e:
    print(f"WARNING — could not read git hash ({e})")
    git_hash = ""

# A header, not a -D flag: a flag that changes every commit misses the build cache for every file.
header_dir = os.path.join(env.subst("$BUILD_DIR"), "fw_commit")
header = os.path.join(header_dir, "fw_commit.h")
content = f'#define FW_COMMIT "{git_hash}"\n'
# Only public material belongs in a device image. A build without a trust
# anchor keeps the local maintenance policy closed.
if env["PIOENV"] == "TRMNL_X_local_verified":
    import hashlib
    import json
    from pathlib import Path

    key = os.getenv("TRMNL_OTA_PUBLIC_KEY")
    release = os.getenv("TRMNL_OTA_RELEASE")
    if key or release:
        if not key or not release or not release.isdecimal() or not 0 < int(release) < 2**32:
            raise ValueError("Set TRMNL_OTA_PUBLIC_KEY and a positive uint32 TRMNL_OTA_RELEASE")
        pem = Path(key).read_text(encoding="ascii").strip() + "\n"
        if (not pem.startswith("-----BEGIN PUBLIC KEY-----\n") or
                not pem.endswith("-----END PUBLIC KEY-----\n") or pem.count("-----BEGIN") != 1):
            raise ValueError("Expected a single PEM public key")
        fingerprint = hashlib.sha256(pem.encode()).hexdigest()
        identity = f'TRMNL_X_local_verified:{int(release)}:{fingerprint}'
        content += f'#define TRMNL_OTA_RELEASE {int(release)}U\n'
        content += f'#define TRMNL_OTA_ID "{identity}"\n'
        content += f'#define TRMNL_OTA_PUBLIC_KEY {json.dumps(pem)}\n'

os.makedirs(header_dir, exist_ok=True)
if not os.path.exists(header) or open(header).read() != content:
    with open(header, "w") as f:
        f.write(content)

print(f"Defining FW_COMMIT: {git_hash}")
env.ProcessFlags(f"-I {header_dir}")
