from pyocd.gdbserver.gdbserver import GDBServer


def report_gdb_ready(notification):
    print(f"GDB server started on port {notification.source.port}", flush=True)


# Older Cortex-Debug releases wait for "started" in the GDB server log.
# pyOCD provides the session object and notifies us after the socket is listening.
session.subscribe(report_gdb_ready, GDBServer.GDBSERVER_START_LISTENING_EVENT)
