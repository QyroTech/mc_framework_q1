import yaml


def load_yaml(path: str) -> dict:
    """加载 YAML 文件，返回 dict。空文件返回空 dict。"""
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}