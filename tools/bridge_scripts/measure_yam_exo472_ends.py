"""EXO-472 wrapper: measure_yam_exo472.py without the whole-arm interference run (axes + ends).
Run: /usr/bin/python3 tools/fusion_run.py tools/bridge_scripts/measure_yam_exo472_ends.py --timeout 900
"""
ONLY = ('axes', 'ends')
exec(compile(open('/Users/esteban/repos/exo/tools/bridge_scripts/measure_yam_exo472.py').read(),
             'measure_yam_exo472.py', 'exec'))
