import importlib.util

collect_ignore_glob = []
if importlib.util.find_spec("build123d") is None:
    collect_ignore_glob = ["test_*.py"]
