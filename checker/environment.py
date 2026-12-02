"""The checker's environment: Python 3.13 with the pinned libraries of checker/requirements.txt
(EXO-885), in a virtual environment outside any checkout, so a `git archive` export of any
commit finds it too.

Where it is: $EXO_CHECKER_VENV when set, else DEFAULT_ROOT/venv-<first 12 hex digits of the
sha256 of requirements.txt> (one environment per pin set: an export of an older commit with
other pins asks for its own).

    python3 -I checker/environment.py setup     make it (SETUP; Homebrew Python 3.13, or --python)
    python3 -I checker/environment.py test      the whole suite in it (extra unittest arguments
                                                pass through, e.g. -k R4-05)
    python3 -I checker/environment.py check     is it there, with every pin? (exit 0 or 2)
    python3 -I checker/environment.py python    print its interpreter's path

run.py and parity.py call `enter` first: started by any Python (tools/run_corpus.py uses the
system 3.9), they re-execute themselves with the environment's interpreter; inside it they
check every pin. A missing environment or a pin that differs stops them with exit status 2 and
a message naming SETUP: there is no fallback to another interpreter or to replaced code.
`describe` is what every card records (interpreter and each pinned version).

Standard library only, Python 3.9 or later: it runs before the environment exists.
"""
import hashlib
import os
import platform
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..'))
REQUIREMENTS = os.path.join(HERE, 'requirements.txt')
VENV_VAR = 'EXO_CHECKER_VENV'           # the environment's directory, when not the default
DEFAULT_ROOT = os.path.join(os.path.expanduser('~'), '.local', 'share', 'exo-checker')
BASE_PYTHON = '/opt/homebrew/bin/python3.13'   # what SETUP builds it from (EXO-902)
PYTHON_VERSION = (3, 13)                # the interpreter the pins are for
SETUP = 'python3 -I checker/environment.py setup'
REEXEC_VAR = 'EXO_CHECKER_REEXEC'       # set across the re-execution: a second miss is an error
EXIT_NO_ENVIRONMENT = 2
# The import names of the pinned libraries the checker's code may import (pip name: import name)
IMPORTS = {'pin': 'pinocchio', 'coal': 'coal', 'numpy': 'numpy', 'scipy': 'scipy',
           'shapely': 'shapely', 'manifold3d': 'manifold3d', 'trimesh': 'trimesh'}


def requirements_sha256(path=REQUIREMENTS):
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def pins(path=REQUIREMENTS):
    """{pip name, lower case: version} of every `name==version` line."""
    out = {}
    with open(path) as fh:
        for line in fh:
            line = line.split('#')[0].strip()
            if not line:
                continue
            name, sep, version = line.partition('==')
            if not sep or not version.strip():
                raise ValueError('%s: %r is not name==version' % (path, line))
            out[name.strip().lower()] = version.strip()
    return out


def venv_dir():
    """The environment's directory: $EXO_CHECKER_VENV, else DEFAULT_ROOT/venv-<pins hash>."""
    return os.environ.get(VENV_VAR) or os.path.join(
        DEFAULT_ROOT, 'venv-' + requirements_sha256()[:12])


def venv_python(venv=None):
    return os.path.join(venv or venv_dir(), 'bin', 'python')


def in_environment(venv=None):
    """Is this interpreter the environment's?"""
    return os.path.realpath(sys.prefix) == os.path.realpath(venv or venv_dir())


def installed(name):
    """The installed version of a distribution, None when it is not installed."""
    try:
        from importlib import metadata
        return metadata.version(name)
    except Exception:
        return None


def pin_problems():
    """Every pin the running interpreter does not meet, and its version when not 3.13."""
    out = []
    if sys.version_info[:2] != PYTHON_VERSION:
        out.append('Python %s, not %d.%d' % (platform.python_version(), *PYTHON_VERSION))
    for name, want in sorted(pins().items()):
        got = installed(name)
        if got != want:
            out.append('%s %s installed, %s pinned' % (name, got or 'not', want))
    return out


def fail(why, out=None):
    (out or sys.stderr).write('checker environment: %s.\nMake it with:\n    %s\n(from the '
                              'repository root or an export of it; %s names another place)\n'
                              % (why, SETUP, VENV_VAR))
    raise SystemExit(EXIT_NO_ENVIRONMENT)


def enter(script, argv=None):
    """Run `script` in the environment: return when this interpreter is the environment's and
    meets every pin; else re-execute the script with the environment's interpreter (-I, the
    same arguments); exit EXIT_NO_ENVIRONMENT, naming SETUP, when there is none or a pin
    differs."""
    venv = venv_dir()
    if in_environment(venv):
        problems = pin_problems()
        if problems:
            fail('%s does not hold the pins of %s: %s' % (venv, REQUIREMENTS,
                                                          '; '.join(problems)))
        return
    py = venv_python(venv)
    if os.environ.get(REEXEC_VAR):
        fail('%s ran, but it is not the environment at %s' % (sys.executable, venv))
    if not os.path.isfile(py):
        fail('no environment at %s' % venv)
    os.environ[REEXEC_VAR] = '1'
    args = list(sys.argv[1:] if argv is None else argv)
    os.execv(py, [py, '-I', os.path.abspath(script)] + args)


def describe():
    """What a card records of the environment it was made in: the interpreter, the platform,
    the sha256 of requirements.txt and the installed version of every pinned distribution."""
    return {'python': platform.python_version(),
            'implementation': platform.python_implementation(),
            'platform': platform.platform(), 'machine': platform.machine(),
            'requirements_sha256': requirements_sha256(),
            'packages': dict((name, installed(name)) for name in sorted(pins()))}


def setup(base=None):
    """Make the environment from `base` (BASE_PYTHON): a venv, every pin from binary wheels,
    then the pins checked."""
    venv, base = venv_dir(), base or BASE_PYTHON
    if not os.path.isfile(base):
        sys.exit('checker environment: no %s to build from (Homebrew python@3.13); name another '
                 'Python 3.13 with --python' % base)
    out = subprocess.check_output([base, '-c',
                                   'import sys; print("%d.%d" % sys.version_info[:2])'])
    if tuple(int(x) for x in out.decode().strip().split('.')) != PYTHON_VERSION:
        sys.exit('checker environment: %s is Python %s, the pins are for %d.%d'
                 % (base, out.decode().strip(), *PYTHON_VERSION))
    if not os.path.isfile(venv_python(venv)):
        subprocess.check_call([base, '-m', 'venv', venv])
    py = venv_python(venv)
    subprocess.check_call([py, '-m', 'pip', 'install', '--quiet', '--disable-pip-version-check',
                           '--only-binary=:all:', '-r', REQUIREMENTS])
    subprocess.check_call([py, '-I', os.path.abspath(__file__), 'check'])
    print('checker environment ready: %s' % venv)


def main(argv):
    cmd = argv[0] if argv else 'check'
    if cmd == 'setup':
        base = argv[argv.index('--python') + 1] if '--python' in argv else None
        setup(base)
    elif cmd == 'check':
        venv = venv_dir()
        if not in_environment(venv):
            if not os.path.isfile(venv_python(venv)):
                fail('no environment at %s' % venv)
            os.execv(venv_python(venv), [venv_python(venv), '-I', os.path.abspath(__file__),
                                         'check'])
        problems = pin_problems()
        if problems:
            fail('%s: %s' % (venv, '; '.join(problems)))
        print('checker environment %s: Python %s, %d pins held' % (
            venv, platform.python_version(), len(pins())))
    elif cmd == 'python':
        print(venv_python())
    elif cmd == 'test':
        venv = venv_dir()
        if not os.path.isfile(venv_python(venv)):
            fail('no environment at %s' % venv)
        os.chdir(REPO)
        os.execv(venv_python(venv), [venv_python(venv), '-I', '-m', 'unittest', 'discover',
                                     '-s', 'checker', '-t', '.'] + argv[1:])
    else:
        sys.exit(__doc__)


if __name__ == '__main__':
    main(sys.argv[1:])
