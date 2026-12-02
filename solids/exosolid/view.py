"""Open a built arm in the OCP CAD viewer (three-cad-viewer, the build123d community viewer),
in a browser, without Fusion.

    solids/.venv/bin/python -m exosolid.view <build dir | file.step> [--port 3939]

Starts the viewer server (`python -m ocp_viewer`, local, offline: its page and JavaScript are
inside the installed package) when none answers on the port, opens the page in the default
browser, waits for the page to register, then sends the STEP assembly: one tree node per
part, the build's colours, clipping planes and the measure tools of the viewer. The server
keeps running after this command ends; reload the page and run the command again to show
another arm. `--screenshot PATH` asks the page for a PNG of what it shows (used to check
that the model really loaded).
"""
import argparse
import glob
import os
import subprocess
import sys
import time
import urllib.request


def server_up(port):
    try:
        with urllib.request.urlopen('http://127.0.0.1:%d/viewer' % port, timeout=1.0) as r:
            return r.status == 200
    except Exception:
        return False


def start_server(port, log_path):
    fh = open(log_path, 'ab')
    subprocess.Popen([sys.executable, '-m', 'ocp_viewer', '--port', str(port), '--theme', 'light'],
                     stdout=fh, stderr=fh, stdin=subprocess.DEVNULL, start_new_session=True)
    for _ in range(100):
        if server_up(port):
            return True
        time.sleep(0.2)
    return False


def browser_registered(port):
    from ocp_viewer import status
    try:
        return bool(status(port=port))
    except Exception:
        return False


def find_step(path):
    """The STEP to show: a .step file as given; in a build directory, the STEP its newest
    report names (EXO-713: never an older STEP left beside a newer failed run), with the
    report's result printed first."""
    import json
    if not os.path.isdir(path):
        return path
    reps = sorted(glob.glob(os.path.join(path, '*.report.json')), key=os.path.getmtime)
    if reps:
        with open(reps[-1]) as fh:
            rep = json.load(fh)
        print('build %s: %s' % (os.path.basename(reps[-1]), rep.get('result')))
        if not rep.get('step'):
            raise SystemExit('that build wrote no STEP: nothing to show')
        step = os.path.join(path, rep['step'])
        if not os.path.isfile(step):
            raise SystemExit('the STEP %s its report names is not in %s' % (rep['step'], path))
        return step
    steps = sorted(glob.glob(os.path.join(path, '*.step')))
    if not steps:
        raise SystemExit('no .step in %s (build it first: python -m exosolid <dump> --out %s)' % (path, path))
    if len(steps) > 1:
        raise SystemExit('%d STEP files and no report in %s: name one of %s' % (len(steps), path, [os.path.basename(x) for x in steps]))
    return steps[0]


def main(argv=None):
    ap = argparse.ArgumentParser(prog='python -m exosolid.view', description=__doc__.split('\n')[0])
    ap.add_argument('path', help='a build directory (its .step) or a .step file')
    ap.add_argument('--port', type=int, default=3939)
    ap.add_argument('--no-browser', action='store_true', help='do not open a browser (one is already open)')
    ap.add_argument('--wait', type=float, default=60.0, help='seconds to wait for the page to register')
    ap.add_argument('--screenshot', default=None, help='after showing, save the page\'s view to this PNG')
    a = ap.parse_args(argv)
    step = os.path.abspath(find_step(a.path))
    if not server_up(a.port):
        log = os.path.join(os.path.dirname(step), 'ocp_viewer.log')
        print('starting the viewer server on port %d (log %s)' % (a.port, log))
        if not start_server(a.port, log):
            raise SystemExit('the viewer server did not answer on port %d' % a.port)
    url = 'http://127.0.0.1:%d/viewer' % a.port
    if not a.no_browser:
        subprocess.call(['open', url])
    print('waiting for the page %s to register' % url)
    t0 = time.time()
    while not browser_registered(a.port):
        if time.time() - t0 > a.wait:
            raise SystemExit('no browser page registered within %.0f s: open %s and run again' % (a.wait, url))
        time.sleep(0.5)
    from build123d import import_step
    from ocp_viewer import save_screenshot, set_port, show
    set_port(a.port)
    asm = import_step(step)
    show(asm, names=[os.path.basename(step)], reset_camera='reset', render_edges=True)
    print('shown: %s' % step)
    if a.screenshot:
        time.sleep(2.0)
        save_screenshot(os.path.abspath(a.screenshot), port=a.port, timeout_s=30)
    return 0


if __name__ == '__main__':
    sys.exit(main())
