"""Use local Edge; do not install or download a second browser."""
import os


def launch_browser(pw):
    executable = os.getenv('PIPERX_UI_BROWSER')
    return pw.chromium.launch(executable_path=executable, channel=None if executable else 'msedge',
                              headless=True, args=['--disable-background-networking', '--disable-crash-reporter',
                                                   '--no-proxy-server', '--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE 127.0.0.1'])
