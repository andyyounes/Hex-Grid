"""Prints which drone and shape classes your qvl version has, with their method signatures.
Run: python cases/12_qdrone_sim/check_qvl.py"""
import importlib
import inspect
import os

import qvl

folder = os.path.dirname(qvl.__file__)
print("qvl folder:", folder)
mods = sorted(f[:-3] for f in os.listdir(folder) if f.endswith(".py") and not f.startswith("_"))
print("modules:", ", ".join(mods))
for m in mods:
    if not any(k in m for k in ("drone", "shape", "actor")):
        continue
    try:
        mod = importlib.import_module("qvl." + m)
    except Exception as e:
        print(f"\nqvl.{m}: could not import ({e})")
        continue
    for name, cls in vars(mod).items():
        if inspect.isclass(cls) and cls.__module__ == mod.__name__:
            print(f"\nqvl.{m}.{name}")
            consts = [k for k, v in vars(cls).items() if k.isupper() and isinstance(v, (int, float))]
            if consts:
                print("  constants:", ", ".join(f"{k}={getattr(cls, k)}" for k in consts))
            for fn, f in inspect.getmembers(cls, inspect.isfunction):
                if not fn.startswith("_"):
                    try:
                        print(f"  {fn}{inspect.signature(f)}")
                    except (TypeError, ValueError):
                        print(f"  {fn}(...)")
