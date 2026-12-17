import sys
from pathlib import Path

# Uses the directory passed as an argument, or defaults to the current directory
root_dir = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()

for path in root_dir.rglob("*.json"):
    if path.is_file():
        print(path)
