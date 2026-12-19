"""Run the Zing macro with error logging. GUI: exec(open("<repo>/cad/run_zing.py").read()) in the FreeCAD Python console.
Headless: cd <repo> && freecadcmd cad/run_zing.py   (renders are skipped without the GUI)"""
import os, traceback, time
_cad = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.path.join(os.getcwd(), "cad")
_macro = os.path.join(_cad, "zing_design.FCMacro"); _log = os.path.join(os.path.dirname(_cad), "out", "run_log.txt")
os.makedirs(os.path.dirname(_log), exist_ok=True); open(_log, "w").write("start %s\n" % time.ctime())
try:
    exec(open(_macro).read(), {"__name__": "__main__", "__file__": _macro})
    open(_log, "a").write("ok %s\n" % time.ctime())
except Exception:
    open(_log, "a").write(traceback.format_exc())
