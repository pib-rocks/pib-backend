#!/usr/bin/env bash
# Optional: install Skill Lab data from a zip into the folder the skill-lab container mounts as
# /data/skill-lab/assets. Not needed any more: the service sets up the twin and the networks of the
# built-in skills itself on its first start, from skill_lab/assets in this repository and pib's robot
# model (skill_lab/twin_assets.py). A zip installed here is used as it is, instead of those.
#
#   PIB_SKILL_LAB_DATA_ZIP=/path/to/skill-lab-data.zip   a local zip (for example copied into the VM), or
#   PIB_SKILL_LAB_DATA_URL=https://.../skill-lab-data.zip and optionally PIB_SKILL_LAB_DATA_SHA256
#
# Without either, nothing is done here.
set -euo pipefail

APP_DIR="${APP_DIR:-/home/pib/app}"
DEST="${PIB_SKILL_LAB_DATA_DIR:-$APP_DIR/data/skill-lab}"
ZIP="${PIB_SKILL_LAB_DATA_ZIP:-}"
URL="${PIB_SKILL_LAB_DATA_URL:-}"

mkdir -p "$DEST"
if [[ -z "$ZIP" && -z "$URL" ]]; then
    echo "Skill Lab data: nothing to install (the Skill Lab sets up its twin and networks itself on its first start)"
    exit 0
fi
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
if [[ -z "$ZIP" ]]; then
    ZIP="$TMP/skill-lab-data.zip"
    curl -fsSL "$URL" -o "$ZIP"
fi
if [[ -n "${PIB_SKILL_LAB_DATA_SHA256:-}" ]]; then
    echo "${PIB_SKILL_LAB_DATA_SHA256}  $ZIP" | sha256sum -c -
fi
# python3 is on every pib; unzip is not (a fresh Ubuntu 24.04 has none)
python3 -m zipfile -e "$ZIP" "$TMP/unpacked"
SRC="$TMP/unpacked"
[[ -d "$SRC/assets" ]] && SRC="$SRC/assets"
if [[ ! -f "$SRC/model/pib.xml" ]]; then
    echo "Skill Lab data: the zip has no model/pib.xml" >&2
    exit 1
fi
# Never overwrite: an existing assets folder is kept beside the new one.
if [[ -d "$DEST/assets" ]]; then
    mv "$DEST/assets" "$DEST/assets.$(date +%Y%m%d-%H%M%S)"
fi
mkdir -p "$DEST/assets"
cp -r "$SRC/." "$DEST/assets/"
echo "Skill Lab data installed in $DEST/assets"
