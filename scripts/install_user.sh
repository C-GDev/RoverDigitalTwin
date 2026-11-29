#!/usr/bin/env bash
# Install the rover twin for another account on this computer, without sudo.
#
#   bash /path/to/RoverDigitalTwin/scripts/install_user.sh [options]
#
# Run it as the new user (it may be run straight from someone else's checkout).
# It installs into that user's home:
#   1. this repository, cloned from GitHub        (~/RoverDigitalTwin)
#   2. Isaac Sim 6.0.0, unzipped from NVIDIA's standalone zip (~/isaac-sim-6.0.0)
#   3. iLoader, the app that sideloads the LiveScanner IPA onto the iPhone
#      (~/Applications/iLoader.AppImage, in the app menu), and the built IPA
#      copied from the script owner's checkout (git does not keep it)
#   4. then scripts/setup_workstation.sh: .venv with PyTorch and nvblox_torch,
#      config/system.env, the GPU checks and the tests.
#
# This is the Ubuntu 22.04 laptop path: the lab workstations (24.04) build
# Isaac Sim 6.1 from source with install_isaacsim.sh instead; pass that build
# with --isaac-root to use it here. The system packages are shared by every
# account, so nothing needs root once they are installed (it says which if not).
# Safe to run again: finished steps are reused.
set -euo pipefail
unset PYTHONPATH                 # ROS's (from ~/.bashrc) breaks pip, pytest and Isaac's Python

REPO_URL="https://github.com/C-GDev/RoverDigitalTwin.git"
BRANCH="team1"
DIR="$HOME/RoverDigitalTwin"
ISAAC_ZIP_NAME="isaac-sim-standalone-6.0.0-linux-x86_64.zip"
ISAAC_ROOT="$HOME/isaac-sim-6.0.0"
ISAAC_ZIP=""
ILOADER_VERSION="v2.4.0"         # the one the lab phones were installed with
ILOADER_URL="https://github.com/nab138/iloader/releases/download/$ILOADER_VERSION/iloader-linux-amd64.AppImage"
ILOADER_SHA256="cb4105f2950f489cb6cc1e4ce2059f50a78930e6e8c90079a114cbe1ba2aa5ca"
ILOADER="$HOME/Applications/iLoader.AppImage"
IPA_DIR="ios/LiveScanner/packages"
MIN_DRIVER=570                   # CUDA 12.8, which the RTX 50xx PyTorch builds need
MIN_FREE_GB=45                   # Isaac Sim ~30 GB unzipped, .venv ~6 GB, pip cache

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<EOF
Usage: bash $(basename "$0") [options]

  --dir PATH         where to clone the repository      (default: $DIR)
  --branch NAME      branch to check out                (default: $BRANCH)
  --isaac-zip PATH   Isaac Sim standalone zip           (default: looks for
                     $ISAAC_ZIP_NAME in your ~/Downloads, then in the
                     Downloads of whoever owns this script)
  --isaac-root PATH  use an Isaac Sim that is already installed (a folder
                     with python.sh) instead of unzipping one
                                                        (default: $ISAAC_ROOT)
  -h, --help         show this help
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --dir)         DIR="$2"; shift 2 ;;
    --branch)      BRANCH="$2"; shift 2 ;;
    --isaac-zip)   ISAAC_ZIP="$2"; shift 2 ;;
    --isaac-root)  ISAAC_ROOT="$2"; shift 2 ;;
    -h|--help)     usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

say()  { printf '\n[install] %s\n' "$*"; }
ok()   { printf '    ok: %s\n' "$*"; }
die()  { printf '\n[install] error: %s\n' "$*" >&2; exit 1; }

# ------------------------------------------------------------------ machine
say "checking the machine"
[ "$(uname -m)" = x86_64 ] || die "x86_64 only (found $(uname -m))"
. /etc/os-release
case "${VERSION_ID:-}" in
  # libfuse2 runs the iLoader AppImage; usbmuxd talks to the iPhone over USB.
  22.04) PACKAGES=(git unzip curl python3-venv python3-pip libglib2.0-0 libgl1 libfuse2 usbmuxd) ;;
  24.04) PACKAGES=(git unzip curl python3-venv python3-pip libglib2.0-0t64 libgl1 libfuse2t64 usbmuxd) ;;
  *) die "Ubuntu ${VERSION_ID:-?}: nvblox_torch is published for 22.04 and 24.04 only" ;;
esac
ok "$PRETTY_NAME, user $(id -un)"

command -v nvidia-smi > /dev/null && nvidia-smi -L > /dev/null 2>&1 || die "no working NVIDIA driver (nvidia-smi)"
GPU="$(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader | head -1)"
DRIVER="${GPU##*, }"
[ "${DRIVER%%.*}" -ge "$MIN_DRIVER" ] || die "driver $DRIVER is too old; CUDA 12.8 needs $MIN_DRIVER or newer"
ok "$GPU"

missing=()
for p in "${PACKAGES[@]}"; do dpkg -s "$p" > /dev/null 2>&1 || missing+=("$p"); done
[ ${#missing[@]} -eq 0 ] || die "missing system packages: ${missing[*]}
    ask someone with sudo to run: sudo apt-get install ${missing[*]}"
ok "system packages present"

free_gb=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc '0-9')
if [ ! -x "$ISAAC_ROOT/python.sh" ] && [ "$free_gb" -lt "$MIN_FREE_GB" ]; then
  die "only $free_gb GB free in $HOME; Isaac Sim and the venv need about $MIN_FREE_GB GB"
fi
ok "$free_gb GB free in $HOME"

# ------------------------------------------------------------------ repository
say "getting the repository ($BRANCH) in $DIR"
if [ -d "$DIR/.git" ]; then
  ok "already cloned at $(git -C "$DIR" rev-parse --abbrev-ref HEAD) $(git -C "$DIR" rev-parse --short HEAD); left as it is"
elif [ -e "$DIR" ] && [ -n "$(ls -A "$DIR" 2>/dev/null)" ]; then
  die "$DIR exists and is not a git checkout: move it away or pass --dir"
else
  git clone --branch "$BRANCH" "$REPO_URL" "$DIR"
  ok "cloned"
fi
[ -x "$DIR/scripts/setup_workstation.sh" ] || die "$DIR has no scripts/setup_workstation.sh: wrong branch?"

# ------------------------------------------------------------------ Isaac Sim
say "Isaac Sim in $ISAAC_ROOT"
if [ -x "$ISAAC_ROOT/python.sh" ]; then
  ok "already installed"
else
  if [ -z "$ISAAC_ZIP" ]; then
    owner_home="$(getent passwd "$(stat -c %U "$SCRIPT_DIR")" | cut -d: -f6)"
    for candidate in "$HOME/Downloads/$ISAAC_ZIP_NAME" "$owner_home/Downloads/$ISAAC_ZIP_NAME"; do
      [ -r "$candidate" ] && { ISAAC_ZIP="$candidate"; break; }
    done
  fi
  [ -n "$ISAAC_ZIP" ] && [ -r "$ISAAC_ZIP" ] || die "no readable $ISAAC_ZIP_NAME: download it from NVIDIA
    (https://docs.isaacsim.omniverse.nvidia.com, Download Isaac Sim) and pass --isaac-zip PATH"
  echo "    unzipping $ISAAC_ZIP (about 25 GB, several minutes)"
  partial="$ISAAC_ROOT.partial"
  rm -rf "$partial"
  mkdir -p "$partial"
  unzip -q "$ISAAC_ZIP" -d "$partial"
  [ -x "$partial/python.sh" ] || die "$ISAAC_ZIP did not unpack to an Isaac Sim (no python.sh)"
  mv "$partial" "$ISAAC_ROOT"
  ok "unzipped"
fi

# The standalone zip asks for no licence on start (only the pip install does).
if [ -x "$ISAAC_ROOT/post_install.sh" ] && [ ! -L "$ISAAC_ROOT/extension_examples" ]; then
  "$ISAAC_ROOT/post_install.sh" > /dev/null 2>&1 || echo "    (post_install.sh failed: only its desktop icon and examples link are missing)"
fi

# ------------------------------------------------------------------ iLoader + IPA
say "iLoader $ILOADER_VERSION in $ILOADER"
if [ -x "$ILOADER" ] && [ "$(sha256sum "$ILOADER" | cut -d' ' -f1)" = "$ILOADER_SHA256" ]; then
  ok "already installed"
else
  mkdir -p "$(dirname "$ILOADER")"
  curl -fsSL -o "$ILOADER.partial" "$ILOADER_URL" || die "could not download $ILOADER_URL"
  [ "$(sha256sum "$ILOADER.partial" | cut -d' ' -f1)" = "$ILOADER_SHA256" ] \
    || { rm -f "$ILOADER.partial"; die "the iLoader download does not match $ILOADER_VERSION's checksum"; }
  chmod +x "$ILOADER.partial"
  mv "$ILOADER.partial" "$ILOADER"
  ok "downloaded"
fi
mkdir -p "$HOME/.local/share/applications"
cat > "$HOME/.local/share/applications/iloader.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=iLoader
Comment=Sideload the LiveScanner IPA onto the iPhone
Exec="$ILOADER" %F
Terminal=false
Categories=Utility;
EOF
ok "in the app menu"

if ls "$DIR/$IPA_DIR"/*.ipa > /dev/null 2>&1; then
  ok "IPA already in $DIR/$IPA_DIR"
else
  owner_repo="$(cd "$SCRIPT_DIR/.." && pwd)"
  if [ "$owner_repo" != "$DIR" ] && ls "$owner_repo/$IPA_DIR"/*.ipa > /dev/null 2>&1; then
    mkdir -p "$DIR/$IPA_DIR"
    cp "$owner_repo/$IPA_DIR"/*.ipa "$DIR/$IPA_DIR/"
    ok "IPA copied to $DIR/$IPA_DIR"
  else
    echo "    no built IPA to copy: build it (ios/LiveScanner/README.md) or copy one into $DIR/$IPA_DIR"
  fi
fi

# ------------------------------------------------------------------ the rest
say "running scripts/setup_workstation.sh (venv, PyTorch, nvblox, checks, tests: 10-20 min)"
"$DIR/scripts/setup_workstation.sh" "$ISAAC_ROOT"

say "installed for $(id -un)"
cat <<EOF
    Dashboard:       $DIR/scripts/dashboard.sh   (then open the address it prints)
    Mapper + twin:   $DIR/scripts/rover_twin.sh
    This account's settings (ROVER_IP, ports): $DIR/config/system.env
    Operations guide: $DIR/docs/operations.md
    Phone app:       open iLoader (app menu), plug in the iPhone, sign in with
                     an Apple ID and install the IPA from $DIR/$IPA_DIR
    The twin's first start compiles shaders and can take several minutes.
EOF
