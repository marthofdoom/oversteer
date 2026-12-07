"""Entry point of the oversteer-proxy system service.

Runs the enabled proxies from the system spec directory until stopped.
Deliberately imports nothing from the GUI so a copy of the `oversteer.proxy`
package plus `oversteer.wheel_ids` is all the service needs (the installer
places such a copy in /usr/local/lib/oversteer-proxy).
"""

import logging
import os
import signal
import sys
import time

from .calibration import CALIBRATION_DIR, UID_FILE, allowed_uids
from .manager import ProxyManager, BUILTIN_DIR, SYSTEM_DIR, STATUS_FILE, shaker_sources
from .shaker_broker import ShakerBroker


def start_shaker_broker(manager, uid_file=UID_FILE, **kw):
    """The hidden seat-shaker controllers' channel (shaker_broker.py), for the user who installed the service: the
    socket is theirs alone. Started before the proxies so the controllers' lights go out first; a failure here
    never keeps the proxies down."""
    uids = allowed_uids(uid_file)
    owner = next((uid for uid in sorted(uids) if uid != 0), None)
    broker = ShakerBroker(lambda: shaker_sources(manager.specs), uids=uids, owner=owner,
                          on_change=manager.write_status, **kw)
    try:
        broker.start()
    except OSError as e:
        logging.warning("seat shaker channel: %s", e)
        return None
    manager.shaker = broker
    return broker


def main():
    logging.basicConfig(level=logging.INFO, format='%(levelname)s: %(message)s')
    manager = ProxyManager(dirs=[BUILTIN_DIR, SYSTEM_DIR], status_file=STATUS_FILE)
    try:        # the app hands calibrations over here (calibration.py); write-only for users, files checked by owner
        os.makedirs(CALIBRATION_DIR, exist_ok=True)
        os.chmod(CALIBRATION_DIR, 0o1733)
    except OSError as e:
        logging.warning("calibration directory: %s", e)
    manager.load()
    start_shaker_broker(manager)
    manager.start()
    stop = {'now': False}

    def handler(signum, frame):
        stop['now'] = True
    signal.signal(signal.SIGTERM, handler)
    signal.signal(signal.SIGINT, handler)
    from .manager import STATUS_HEARTBEAT
    last = time.time()
    while not stop['now']:
        time.sleep(0.5)
        if time.time() - last >= STATUS_HEARTBEAT:
            manager.write_status()
            last = time.time()
    manager.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
