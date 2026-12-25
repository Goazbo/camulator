#!/usr/bin/env python3
"""Download the pub_ sample programs into ../data and check their sha256.

They are GPL and AGPL files and are deliberately not kept in this repository.
Standard library only. Usage: python3 fetch_public.py
"""
import hashlib
import os
import sys
import urllib.request

RAW = "https://raw.githubusercontent.com/"
CAMOTICS = RAW + "CauldronDevelopmentLLC/CAMotics/e84665f2fa9d1151f03282ac7e01320bc65e015b/examples/"
LINUXCNC = RAW + "LinuxCNC/linuxcnc/183369e52b6361abc377fe79a9d0750d68629a97/nc_files/"
OPENCHUCK = RAW + "OpenChuckCAM/OpenChuckCAM/5a5d7b7da180aa111d80cd2403eae384e3fec48d/testdata/golden/reference/"

FILES = {
    "pub_3axis_scorpion.nc": (CAMOTICS + "scorpion/scorpion.nc", 
        "237ab729c95c191687489ed9228ded17d5fb912dc85802d9233dc6970fd886ba"),
    "pub_3axis_buildbotics_logo.nc": (CAMOTICS + "buildbotics/buildbotics.gcode", 
        "ef33ce80cf40adf1c63c3ed9ed1ce0cf5b6ef25a57e8d2b52dc70e1736878634"),
    "pub_3axis_arcspiral.nc": (LINUXCNC + "arcspiral.ngc", 
        "f0d6cb86835cbd390aff4b0a6ffb867d4ce017ab01efdbdda4949db6deebb626"),
    "pub_4axis_cone_indexed.nc": (OPENCHUCK + "cone_indexed_linuxcnc.ngc", 
        "892dce992384a2286cfc40fc185dc5a6175e9f1b930bfbe759cebf3d8d0b90a5"),
    "pub_4axis_cone_helical.nc": (OPENCHUCK + "cone_linuxcnc.ngc", 
        "2555b8f84615de1484ad3c3be9501a1c2fabe8c73dec24430ed8787352bafbc7"),
    "pub_4axis_groove.nc": (OPENCHUCK + "groove_linuxcnc.ngc", 
        "2cff1646bca6d806006147a9573cd387a3d90c994e7ebe5bb6311d7e0be77423"),
}


def main():
    data = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")
    bad = 0
    for name, (url, want) in FILES.items():
        path = os.path.join(data, name)
        if os.path.exists(path):
            with open(path, "rb") as f:
                body = f.read()
        else:
            with urllib.request.urlopen(url, timeout=60) as r:
                body = r.read()
        got = hashlib.sha256(body).hexdigest()
        if got != want:
            print(f"{name}: sha256 is {got}, expected {want}", file=sys.stderr)
            bad += 1
            continue
        with open(path, "wb") as f:
            f.write(body)
        print(name, "ok")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
