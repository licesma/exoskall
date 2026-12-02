"""EXO-636 scratch: checker/parity.py with only rule 1 imported (another rule's work in
progress may not import). Same functions, read from parity.py's source."""
import sys, types
REPO = '/Users/esteban/repos/exo'
sys.path.insert(0, REPO)
import checker.rule1_builds as r1
fake = types.ModuleType('checker.rules'); fake.RULES = (r1,)
sys.modules['checker.rules'] = fake
src = open(REPO + '/checker/parity.py').read()
mod = types.ModuleType('parity_r1'); mod.__file__ = REPO + '/checker/parity.py'
exec(compile(src.replace("if __name__ == '__main__':", "if False:"), 'parity.py', 'exec'), mod.__dict__)
sys.exit(mod.main(sys.argv[1:]))
