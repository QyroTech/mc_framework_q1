# -*- coding: utf-8 -*-
"""ONNX runtime utilities for RL runners.

Provides a factory function for creating ONNX inference sessions with consistent configuration.
"""
import onnxruntime as ort


def create_onnx_session(model_path: str, providers: list = None) -> ort.InferenceSession:
    """Create ONNX inference session with optimized single-threaded configuration.

    All RL runners use identical session options for deterministic inference:
    - Single intra-op thread (no parallelism overhead)
    - Single inter-op thread (no graph parallelism)
    - Sequential execution mode (simpler scheduling)
    - CPU execution provider (portable, deterministic)

    Args:
        model_path: Path to .onnx model file
        providers: List of execution providers (default: ['CPUExecutionProvider'])

    Returns:
        Initialized InferenceSession ready for inference
    """
    if providers is None:
        providers = ["CPUExecutionProvider"]

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    opts.inter_op_num_threads = 1
    opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL

    return ort.InferenceSession(model_path, sess_options=opts, providers=providers)
