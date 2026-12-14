from setuptools import setup, find_packages

setup(
    name="pb_mc_framework",
    version="0.1.0",
    packages=find_packages(),
    install_requires=[
        "numpy",
        "loguru",
        "onnxruntime",
    ],
    description="A lightweight Python framework for robot motion control over ROS2",
    author="qyro",
)
