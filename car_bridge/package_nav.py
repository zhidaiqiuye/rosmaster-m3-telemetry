"""Build the standalone Jetson bundle using only the Python standard library."""
from pathlib import Path
import tarfile

root = Path(__file__).resolve().parent
with tarfile.open(root / 'm3-nav.tar.gz', 'w:gz') as bundle:
    bundle.add(root / 'jetson_nav.py', 'm3-nav/jetson_nav.py')
    for name in ('__init__', 'laser', 'navigation', 'onboard'):
        bundle.add(root.parent / 'server' / 'app' / f'{name}.py', f'm3-nav/app/{name}.py')
