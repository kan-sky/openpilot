"""시간대를 일반 파일로 저장한다. AGNOS가 부팅할 때마다 이 파일을 touch하는데, 읽기 전용 영역을 가리키는 링크면 실패한다."""
from pathlib import Path
import subprocess
import time

ZONEINFO_DIR = Path("/usr/share/zoneinfo")
LOCALTIME_PATH = Path("/data/etc/localtime")


def zone_path(name: str) -> Path:
  if not isinstance(name, str) or not name or name.startswith("/") or ".." in name.split("/"):
    raise ValueError("Invalid timezone name")
  zone = (ZONEINFO_DIR / name).resolve(strict=True)
  if not zone.is_relative_to(ZONEINFO_DIR) or not zone.is_file():
    raise ValueError("Invalid timezone path")
  with zone.open("rb") as f:
    if f.read(4) != b"TZif":
      raise ValueError("Not a timezone file")
  return zone


def install_zone(name: str) -> bool:
  """같은 시간대를 가리키는 링크도 일반 파일로 바꾼다. 바꿨으면 True"""
  zone = zone_path(name)
  dest = LOCALTIME_PATH
  if not dest.is_symlink() and dest.is_file() and dest.read_bytes() == zone.read_bytes():
    return False

  # /data/etc는 root 소유. 이름 바꾸기가 성공할 때까지 기존 파일을 남겨 둔다
  tmp = subprocess.check_output(["sudo", "-n", "mktemp", str(dest) + ".XXXXXXXX"], text=True).strip()
  try:
    subprocess.run(["sudo", "-n", "install", "-m", "0644", str(zone), tmp], check=True)
    subprocess.run(["sudo", "-n", "mv", "-T", tmp, str(dest)], check=True)
  except BaseException:
    subprocess.run(["sudo", "-n", "rm", "-f", tmp], check=False)
    raise
  time.tzset()
  return True


def migrate_zone_link() -> None:
  if LOCALTIME_PATH.is_symlink():
    install_zone(str(LOCALTIME_PATH.resolve(strict=True).relative_to(ZONEINFO_DIR)))
