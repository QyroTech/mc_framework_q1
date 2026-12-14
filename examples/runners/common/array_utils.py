import numpy as np

def ensure_array(name: str, values, n: int) -> np.ndarray:
    if len(values) < n:
        raise RuntimeError(f"{name} length {len(values)} is less than required {n}")
    return np.array(values[:n], dtype=np.float32)