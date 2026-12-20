import traceback, time
_log = r"D:\Projects\zing\run_log.txt"
open(_log, "w").write("start %s\n" % time.ctime())
try:
    exec(open(r"D:\Projects\zing\zing_design.FCMacro").read(), {"__name__": "__main__"})
    open(_log, "a").write("ok %s\n" % time.ctime())
except Exception:
    open(_log, "a").write(traceback.format_exc())
