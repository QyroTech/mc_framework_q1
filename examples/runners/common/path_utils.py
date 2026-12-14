import os

def ensure_absolute_path(base_dir: str, path: str) -> str:
    if not path:
        return ""
    if os.path.isabs(path):
        return path
    return os.path.abspath(os.path.join(base_dir, path))

def resolve_runner_cfg_path(config_root: str, path: str) -> str:
    """
    Resolve runner cfg_path to absolute path.

    Args:
        config_root: Base directory for relative path resolution
        path: cfg_path (empty, relative, or absolute)

    Returns:
        Absolute path, or empty string if path is empty
    """
    if not path:
        return ""
    if os.path.isabs(path):
        return path
    return os.path.abspath(os.path.join(config_root, path))