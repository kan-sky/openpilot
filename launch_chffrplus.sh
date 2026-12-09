#!/usr/bin/env bash

if [ ! -f "./boot_finish" ]; then
  mount -o rw,remount /system
  chmod 755 ./restart.sh

  if [ ! -f "/data/params/d/DongleId" ]; then
    echo -n "UnregisteredDevice" > /data/params/d/DongleId
  fi
  rm -f /data/params/d/Offroad_UnregisteredHardware
  touch ./boot_finish
else
  chmod 644 ./boot_finish
fi

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

# Kans: AGNOS venv(/usr/local/venv)는 시스템 파티션이라 평소 읽기 전용이다. 첫 부팅(boot_finish 없음)에만
# rw로 다시 마운트되므로, 재시작 후 설치하면 Read-only file system으로 실패한다.
# 설치가 필요할 때 venv가 쓰기 가능하도록 다시 마운트하고, 그래도 안 되면 /data/pylibs(PYTHONPATH에 포함)에 설치한다
PIP_TARGET_ARGS=()
function prepare_pip_target {
  local site
  site="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])' 2>/dev/null)"
  if [ -n "$site" ] && [ ! -w "$site" ]; then
    sudo mount -o rw,remount /system > /dev/null 2>&1 || mount -o rw,remount /system > /dev/null 2>&1
    sudo mount -o rw,remount / > /dev/null 2>&1
  fi
  if [ -n "$site" ] && [ -w "$site" ]; then
    PIP_TARGET_ARGS=()
  else
    echo "python venv is read-only, installing into /data/pylibs."
    mkdir -p /data/pylibs
    PIP_TARGET_ARGS=(--target /data/pylibs)
  fi
}

# Kans: check install carrot package
function ensure_python_package {
  # Installing/updating this fork always happens over a network connection
  # (comma devices - C3X, C4 - can't even be set up without WiFi/internet in
  # the first place, and a later `git pull` needs the same), so there is no
  # real "must boot with zero network" case to design around here - unlike
  # carrot-wip, which bundles offline wheels for that scenario. Installs
  # straight into the running Python's own environment (confirmed writable on
  # real devices - carrot features have been `pip install`ed directly before).
  local import_name="$1"
  local package_name="$2"
  local required="${3:-0}"

  if python3 -c "import ${import_name}" > /dev/null 2>&1; then
    echo "${package_name} already installed."
    return 0
  fi

  echo "${package_name} not found, installing."
  prepare_pip_target
  # Kans: pip는 휠을 TMPDIR(/tmp, 작은 tmpfs)에 풀었다가 옮긴다. av(약 40 MB 휠)가 들어가는 aiortc는
  # 여기서 No space left on device로 실패하므로 임시 폴더를 /data에 둔다
  mkdir -p /data/tmp/pip
  if TMPDIR=/data/tmp/pip python3 -m pip install --disable-pip-version-check --no-input --timeout 15 --retries 2 \
       "${PIP_TARGET_ARGS[@]}" --upgrade "$package_name" && \
     python3 -c "import ${import_name}" > /dev/null 2>&1; then
    echo "${package_name} installed."
    return 0
  fi

  # Keep the actual import error visible when installation could not repair it.
  python3 -c "import ${import_name}" >&2
  if [ "$required" = "1" ]; then
    echo "Required Python package ${package_name} is unavailable; not starting openpilot."
    return 1
  fi

  echo "Optional Python package ${package_name} is unavailable; continuing without it."
  return 0
}

function bootstrap_runtime_dependencies {
  # Full carrot-wip package set, bundled up front so a future carrot feature
  # port doesn't need its own dependency-install pass. Required (1) packages
  # block boot on failure - a bare install failure here means something is
  # actually wrong (not "no WiFi", since getting this code onto the device at
  # all already required a network connection).
  local failed=0
  ensure_python_package serial pyserial 1 || failed=1
  ensure_python_package msgpack msgpack 1 || failed=1
  ensure_python_package aiohttp aiohttp 1 || failed=1
  ensure_python_package av av 1 || failed=1
  ensure_python_package aiortc "aiortc==1.14.0" 1 || failed=1
  ensure_python_package psutil psutil 1 || failed=1
  ensure_python_package crcmod crcmod-plus 1 || failed=1
  ensure_python_package jsonrpc json-rpc 1 || failed=1
  ensure_python_package qrcode qrcode 1 || failed=1
  [ "$failed" = "0" ] || return 1

  ensure_python_package brotli brotli 0
  ensure_python_package usb pyusb 0
  # 콤마가 pyzmq 의존성을 제거해 AGNOS venv에 없을 수 있음 (carrot_man 7710 명령 소켓용)
  ensure_python_package zmq pyzmq 0

  # carrot-wip pins this for its Xiaoge lane/BSD inference feature (not yet
  # ported to 196). Optional (0): harmless no-op until then.
  ensure_python_package cv2 "opencv-python-headless==4.13.0.92" 0 --no-deps

  ensure_python_package shapely shapely 1 --no-deps
}

# Kans: 부팅 직후에는 와이파이/DNS가 아직 안 올라와 pip가 pypi.org 이름 해석에 실패한다.
# 이름 해석이 될 때까지 최대 $1초 기다린다
function wait_for_pypi {
  local timeout="${1:-60}"
  local waited=0
  while ! timeout 5 python3 -c "import socket; socket.getaddrinfo('pypi.org', 443)" > /dev/null 2>&1; do
    if [ "$waited" -ge "$timeout" ]; then
      echo "pypi.org not reachable after ${timeout}s."
      return 1
    fi
    sleep 2
    waited=$((waited + 2))
  done
  return 0
}

# Kans: 필수 패키지 import 이름 (bootstrap_runtime_dependencies의 필수(1) 목록과 같게 유지)
REQUIRED_IMPORTS="serial msgpack aiohttp av aiortc psutil crcmod jsonrpc qrcode shapely"

function required_deps_present {
  python3 -c "import $(echo $REQUIRED_IMPORTS | tr ' ' ',')" > /dev/null 2>&1
}

# Kans: 네트워크(pypi.org)가 될 때만 pip를 돌리고, 안 되면 pip 실패를 반복하지 않고 네트워크만 기다린다.
# 플래시 직후처럼 와이파이가 늦게 붙어도 최대 BOOTSTRAP_MAX_WAIT초 안에 포기하고 부팅을 계속한다
# (화면/SSH를 쓸 수 있어야 원인을 볼 수 있다). 빠진 패키지는 /data/bootstrap_deps.log에 남긴다
BOOTSTRAP_MAX_WAIT=180
function bootstrap_with_retry {
  local log="/data/bootstrap_deps.log"
  local deadline=$((SECONDS + BOOTSTRAP_MAX_WAIT))
  local round=0
  local remaining

  # 필수 패키지가 모두 있으면 네트워크를 기다리지 않는다. 선택 패키지는 지금 네트워크가 될 때만 시도한다
  if required_deps_present; then
    if wait_for_pypi 0 > /dev/null; then
      bootstrap_runtime_dependencies
    fi
    rm -f "$log"
    return 0
  fi

  while [ "$round" -lt 5 ]; do
    round=$((round + 1))
    remaining=$((deadline - SECONDS))
    [ "$remaining" -lt 0 ] && remaining=0
    if ! wait_for_pypi "$remaining"; then
      break
    fi
    if bootstrap_runtime_dependencies; then
      rm -f "$log"
      return 0
    fi
    echo "bootstrap round ${round} failed."
    [ "$SECONDS" -ge "$deadline" ] && break
    sleep 5
  done

  {
    date
    echo "required python packages still missing; continuing boot."
    local name
    for name in $REQUIRED_IMPORTS; do
      python3 -c "import ${name}" > /dev/null 2>&1 || echo "missing: ${name}"
    done
  } > "$log" 2>&1
  return 1
}

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  rm -f /data/scons_cache/config.lock

  # set success flag for current boot slot
  sudo abctl --set_success

  # TODO: do this without udev in AGNOS
  # udev does this, but sometimes we startup faster
  sudo chgrp gpu /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0
  sudo chmod 660 /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0
  sudo chgrp audio /dev/snd/*C*
  sudo chmod 660 /dev/snd/*C*

  # Check if AGNOS update is required
  if [ "$(< /VERSION)" != "$AGNOS_VERSION" ]; then
    AGNOS_PY="$DIR/openpilot/common/hardware/comma/agnos.py"
    MANIFEST="$DIR/openpilot/system/hardware/comma/agnos.json"
    if "$AGNOS_PY" --verify "$MANIFEST"; then
      sudo reboot
    fi
    while true; do
      "$DIR/openpilot/common/hardware/comma/updater" "$AGNOS_PY" "$MANIFEST"
    done
  fi
}

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f "$DIR/.git/index.lock"

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find "${DIR}/.git" -newer "${DIR}/.overlay_init" | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv "$DIR" /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" "$DIR"
          cd "$DIR"
          # releases before the openpilot/ move can't swap AGNOS on newer AGNOS, use ours
          [ ! -L system/hardware/tici/agnos.json ] && /data/safe_staging/old_openpilot/openpilot/common/hardware/comma/agnos.py --verify system/hardware/tici/agnos.json && sudo reboot

          echo "Restarting launch script ${LAUNCHER_LOCATION}"
          unset AGNOS_VERSION
          exec "${LAUNCHER_LOCATION}"
        else
          echo "openpilot backup found, not updating"
          # TODO: restore backup? This means the updater didn't start after swapping
        fi
      fi
    fi
  fi

  # handle pythonpath
  ln -sfn "$(pwd)" /data/pythonpath
  export PYTHONPATH="$PWD:/data/pylibs"

  # submodule package symlinks for PYTHONPATH imports on device.
  # on PC these come from editable installs via pyproject.toml / uv.
  ln -sfn msgq_repo/msgq msgq
  ln -sfn opendbc_repo/opendbc opendbc
  ln -sfn rednose_repo/rednose rednose
  ln -sfn teleoprtc_repo/teleoprtc teleoprtc
  ln -sfn tinygrad_repo/tinygrad tinygrad

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log

  # SCons imports some of these dependency modules while building Params, so
  # bootstrap them before the first SCons invocation. Runs unconditionally
  # (including on prebuilt images) - each package's own already-installed
  # check makes that a fast no-op when nothing's missing.
  bootstrap_with_retry

  # start manager
  cd openpilot/system/manager
  if [ ! -f "$DIR/prebuilt" ]; then
    ./build.py
  fi
  ./manager.py

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
