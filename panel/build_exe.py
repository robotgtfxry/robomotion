"""Buduje samodzielny program panelu (PyInstaller).

Na Windows powstaje dist/RobomotionPanel.exe, na Linuxie dist/RobomotionPanel.
PyInstaller nie buduje pod inny system – exe dla Windows robi GitHub Actions
(.github/workflows/panel.yml) albo ten skrypt uruchomiony na Windows.

    pip install pyinstaller pyserial
    python panel/build_exe.py
"""
import os
from pathlib import Path

import PyInstaller.__main__

here = Path(__file__).resolve().parent
root = here.parent
PyInstaller.__main__.run([
    str(here / "robomotion_panel.py"),
    "--name", "RobomotionPanel",
    "--onefile", "--windowed", "--noconfirm", "--clean",
    "--add-data", f"{here / 'robot.json'}{os.pathsep}.",
    "--add-data", f"{here / 'przyklady'}{os.pathsep}przyklady",
    "--hidden-import", "serial.tools.list_ports",
    "--distpath", str(root / "dist"),
    "--workpath", str(root / "build"),
    "--specpath", str(root / "build"),
])
