from pyocd.core.target import Target
from pyocd.gdbserver.gdbserver import GDBServer


def did_reset(core, reset_type):
    if reset_type is Target.ResetType.SYSRESETREQ and session.command in ("flash", "load"):
        core.resume()
        # Keep the firmware's DWT trace enabled when closing the session.
        session.options.set("resume_on_disconnect", False)


def report_gdb_ready(notification):
    print(f"GDB server started on port {notification.source.port}", flush=True)


# Older Cortex-Debug releases wait for "started" in the GDB server log.
# pyOCD provides the session object and notifies us after the socket is listening.
session.subscribe(report_gdb_ready, GDBServer.GDBSERVER_START_LISTENING_EVENT)
